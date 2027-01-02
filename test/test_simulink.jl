using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

module SimulinkTests

# Imports Simulink® models and compares their results with those of Simulink itself, which simulink/make_reference.m
# saved. The small models here are written as the XML that such files contain.
using Embody, Test
import HTTP, JSON
using Embody: Subsystem, Outport, Constant, translate_matlab, ZipFile, document

const FOLDER = joinpath(@__DIR__, "simulink")
const VARIABLES = (STOP = 5, K = 1.5, GAINS = [2, -3], T = 0.1)

# An `.slx` file with these files inside.
function write_slx(parts...)
    path = tempname() * ".slx"
    archive = ZipFile.Writer(path)
    for (name, text) in parts
        write(ZipFile.addfile(archive, name), text)
    end
    close(archive)
    return path
end
diagram(inside) = "<ModelInformation><Model><System>$inside</System></Model></ModelInformation>"
small_model(inside) = write_slx("simulink/blockdiagram.xml" => diagram(inside))

function block(id, type, name = type; inside = "", settings...)
    values = join("<P Name=\"$key\">$value</P>" for (key, value) in settings)
    return "<Block BlockType=\"$type\" Name=\"$name\" SID=\"$id\">$values$inside</Block>"
end
line(from, to) = "<Line><P Name=\"Src\">$from#out:1</P><P Name=\"Dst\">$to</P></Line>"
import_small(inside...; variables...) = import_simulink(small_model(join(inside)), nothing; variables...)

function read_reference(file = "blocks.csv")
    lines = readlines(joinpath(FOLDER, file))
    data = reduce(vcat, [parse.(Float64, split(line, ','))' for line in lines[2:end]])
    return split(lines[1], ','), data
end

# Give the empty subsystems outputs, so that the model can run.
function fill_holes!(model)
    for part in model.blocks
        part isa Subsystem || continue
        inside = part.model
        fill_holes!(inside)
        for (k, port) in enumerate(copy(inside.blocks))
            port isa Outport && !haskey(inside.sources, (k, 1)) || continue
            name = inside.names[k]
            add!(inside, "zero_$name", Constant(0.0))
            connect!(inside, "zero_$name.out" => "$name.in")
        end
    end
end

# The values of a signal at these times, with a line between two steps.
function values_at(out, signal, times)
    values = out[signal]
    at(i) = vec(collect(selectdim(values, 1, i)))
    return reduce(vcat, map(times) do time
        i = searchsortedlast(out.time, time)
        j = min(i + 1, length(out.time))
        part = out.time[j] == out.time[i] ? 0.0 : (time - out.time[i]) / (out.time[j] - out.time[i])
        (at(i) .+ part .* (at(j) .- at(i)))'
    end)
end

@testset "the same results as Simulink, from $file" for file in ("blocks.slx", "blocks_r2014b.slx")
    model, report = import_simulink(joinpath(FOLDER, file), nothing; VARIABLES...)
    # These two are refused on purpose.
    @test [note.block for note in report.notes if note.kind == :missing] == ["sawtooth", "state space"]
    @test_throws "unconnected" simulate(model; stop = 1)
    fill_holes!(model)
    # The first output differs, so its integral is off by half a step. The report says so.
    @test any(note -> note.block == "discrete trapezoidal" && occursin("first output", note.message), report.notes)
    refused = ("sawtooth.", "state_space.", "discrete_trapezoidal.")

    out = simulate(model; stop = 5, method = "rk4", step = 0.001)
    heads, data = read_reference()
    compared = 0
    for (k, port) in enumerate(model.blocks)
        port isa Outport || continue
        signal = Embody.output_name(model, model.sources[(k, 1)])
        any(name -> startswith(signal, name), refused) && continue
        columns = findall(startswith(model.names[k] * "["), heads)
        found = values_at(out, signal, data[:, 1])
        # Simulink itself is less accurate where the limit of a rate begins and ends.
        tolerance = startswith(signal, "rate_limiter.") ? 0.02 : 2e-3
        same = size(found, 2) == length(columns) && maximum(abs, found - data[:, columns]) < tolerance
        same || @info "different from Simulink" signal
        @test same
        compared += 1
    end
    @test compared >= 80

    # Everything is still there after saving.
    path = tempname() * ".toml"
    save_model(path, model)
    loaded = load_model(path)
    @test document(loaded)["blocks"] == document(model)["blocks"]
    @test document(loaded)["connections"] == document(model)["connections"]
    @test loaded.drawing.document["variables"]["K"] == 1.5
end

@testset "library blocks give the same results as Simulink" begin
    model, report = import_simulink(joinpath(FOLDER, "library.slx"), nothing; P = 1.2, I = 2)
    @test sort([note.block for note in report.notes]) == String[]
    # Not with fixed steps, which would see a trigger or a reset only at the next step.
    out = simulate(model; stop = 5, reltol = 1e-8, abstol = 1e-9, maxstep = 0.0005)
    heads, data = read_reference("library.csv")
    compared = 0
    for (k, port) in enumerate(model.blocks)
        port isa Outport || continue
        signal = Embody.output_name(model, model.sources[(k, 1)])
        columns = findall(startswith(model.names[k] * "["), heads)
        found = values_at(out, signal, data[:, 1])
        same = size(found, 2) == length(columns) && maximum(abs, found - data[:, columns]) < 2e-3
        same || @info "different from Simulink" signal
        @test same
        compared += 1
    end
    @test compared == 49
end

# The largest difference at each output of a model from the results of Simulink.
function differences(model, out, heads, data)
    return map(filter(k -> model.blocks[k] isa Outport, eachindex(model.blocks))) do k
        signal = Embody.output_name(model, model.sources[(k, 1)])
        columns = findall(startswith(model.names[k] * "["), heads)
        found = values_at(out, signal, data[:, 1])
        return signal => size(found, 2) == length(columns) ? maximum(abs, found - data[:, columns]) : Inf
    end
end

@testset "MATLAB functions give the same results as Simulink, from $file" for file in ("functions.slx", "functions_r2014b.slx")
    model, report = import_simulink(joinpath(FOLDER, file), nothing)
    @test isempty(report.notes)
    out = simulate(model; stop = 5, maxstep = 0.001)
    found = differences(model, out, read_reference("functions.csv")...)
    @test length(found) == 15
    for (signal, difference) in found
        difference < 2e-3 || @info "different from Simulink" signal difference
        @test difference < 2e-3
    end
end

@testset "switches, flip-flops and level resets give the same results as Simulink, from $file" for file in ("switches.slx", "switches_r2014b.slx")
    model, report = import_simulink(joinpath(FOLDER, file), nothing)
    @test only(report.notes).block == "level trapezoidal" && occursin("first output", only(report.notes).message)
    out = simulate(model; stop = 5, reltol = 1e-8, abstol = 1e-9, maxstep = 0.001)
    found = differences(model, out, read_reference("switches.csv")...)
    @test length(found) == 38
    for (signal, difference) in found
        # Its first step makes a difference until the first reset.
        limit = signal == "level_trapezoidal.out" ? 0.02 : 2e-3
        difference < limit || @info "different from Simulink" signal difference
        @test difference < limit
    end
end

@testset "code of MATLAB functions" begin
    formula(code, sizes...) = Embody.function_formula(code, collect(Embody.Dims, sizes))["expression"]
    body(text, sizes...) = formula("function y = f(u)\n$text", sizes...)
    @test body("y = u;", (2,)) == "u[1]; u[2]" && body("y = 1;", (9,)) == "1"
    @test body("y = u;\ny(isnan(y)) = 0;", ()) == "u != u ? 0 : u"
    @test body("y = 2*u/3 + u.^2;", (2,)) == "2 * u[1] / 3 + u[1]^2; 2 * u[2] / 3 + u[2]^2"
    @test body("m = isinf(u); y = u; y(m | u == 3) = u(2);", (2,)) ==
          "abs(u[1]) == Inf || u[1] == 3 ? u[2] : u[1]; abs(u[2]) == Inf || u[2] == 3 ? u[2] : u[2]"
    @test formula("% comment\nfunction [ y ] = f( p, q )\ny = p + q(1); y(2) = 5;\nend\nfunction g\nx = 3;\nend", (2,), (3,)) == "a[1] + b[1]; 5"
    for (text, why) in ("if u > 1, y = 1; end" => "simple assignments", "y = u*u;" => "matrices", "y = 1/u;" => "matrices", "y = u^2;" => "matrices",
        "y = u';" => "rearranges", "y = [u; 1];" => "rearranges", "y = sum(u);" => "`sum`", "y = K*u;" => "`K`", "y = u(3);" => "u(3)",
        "x = u;" => "does not set `y`", "y = py.log(u);" => "cannot read", "y = u; y(3) = 1;" => "does not exist",
        "y = u; y(u) = 1;" => "which elements", "y = u; y(u > 1) = u;" => "different values", "persistent n; y = u;" => "simple assignments",
        "y = u; z = 1; y(z > 0) = 1;" => "which elements", join(fill("u = u.*u; ", 30)) * "y = u;" => "too long")
        @test_throws why body(text, (2,))
    end
    @test_throws "begin like" formula("y = 1;", ())
    @test_throws "2 inputs" formula("function y = f(a, b)\ny = a;", ())

    # A function in a file goes before one of MATLAB with the same name.
    call(name; settings...) = block(1, "Constant"; Value = "[1 2]") * block(2, "MATLABFcn", "f"; MATLABFcn = name, settings...) * line(1, "2#in:1")
    path = small_model(call("sin"))
    folder = mktempdir()
    path = mv(path, joinpath(folder, "model.slx"))
    expression() = first(import_simulink(path, nothing)).blocks[2].expression
    @test expression() == "sin(u[1]); sin(u[2])"
    write(joinpath(folder, "sin.m"), b"function y = sin(u) % gr\xfc\xdfe\ny = -u;")       # not in UTF-8
    @test expression() == "-u[1]; -u[2]"
    why(name; settings...) = only(last(import_small(call(name; settings...))).notes).message
    @test occursin("no `other.m`", why("other")) && occursin("`OutputDimensions`", why("u(1)"; OutputDimensions = "2"))
    # The editor sends only the model.
    result = Embody.convert_simulink(Embody.read_simulink("model.slx", read(small_model(call("other")))), "model.slx", Dict{String, Any}(), nothing)
    @test occursin("did not find the folder", only(result.report.notes).message)
end

@testset "Julia functions in place of MATLAB functions" begin
    workspace = Module(:Workspace)
    Core.eval(workspace, :(flip(u) = -reverse(u)))
    Core.eval(workspace, :(both(a, b) = (sum(a) + b, b > 1)))
    Core.eval(workspace, :(total(u) = sum(u)))
    folder = mktempdir()
    source = block(1, "Constant"; Value = "[1 2]")
    call(name; settings...) = source * block(2, "MATLABFcn", "f"; MATLABFcn = name, settings...) * line(1, "2#in:1")
    function import_with(functions, inside; workspace = workspace)
        write(joinpath(folder, "importer.toml"), functions)
        path = mv(small_model(inside), joinpath(folder, "model.slx"); force = true)
        return import_simulink(path, workspace)
    end
    result(model, name) = simulate(model; stop = 1)[name][end, :]

    # It goes before a function of MATLAB, and before one in a file.
    write(joinpath(folder, "publish.m"), "function y = publish(u)\ny = u;")
    table = "[functions]\nsin = \"flip\"\npublish = \"flip\"\nadd = \"total\"\n"
    for name in ("sin", "publish", "publish(u)")
        model, report = import_with(table, call(name))
        @test isempty(report.notes) && model.blocks[2] isa JuliaFunction && result(model, "f.y") == [-2, -1]
    end
    @test first(import_with(table, call("cos"))).blocks[2] isa Formula
    model, _ = import_with(table, call("add"; OutputDimensions = "1"))
    @test result(model, "f.y") == [3]
    path = joinpath(folder, "model.toml")
    save_model(path, model)
    @test result(load_model(path, workspace), "f.y") == [3]

    # A `MATLAB Function` block goes by the name in its code.
    code = "% both\nfunction [s, big] = add_up(a, b)\nfor k = 1:2, end"
    function with_code(functions)
        write(joinpath(folder, "importer.toml"), functions)
        file = Embody.read_simulink(small_model(source * block(3, "Constant"; Value = "5") *
            block(2, "SubSystem", "f"; SFBlockType = "MATLAB Function", inside = "<PortCounts in=\"2\" out=\"2\"/><System/>") *
            line(1, "2#in:1") * line(3, "2#in:2")))
        file = Embody.SimulinkFile(file.top, file.defaults, file.solver, Dict("f" => code), file.charts, folder, Embody.read_function_choices(folder))
        return Embody.convert_simulink(file, "model.slx", Dict{String, Any}(), workspace)
    end
    imported = with_code("[functions]\nadd_up = { function = \"both\", outputs = \"s, big\" }")
    @test isempty(imported.report.notes)
    @test result(imported.model, "f.s") == [8] && result(imported.model, "f.big") == [1]
    @test occursin("list them as `outputs`", first(with_code("[functions]\nadd_up = \"both\"").report.notes).message)

    # A Julia file with its name goes before the MATLAB file. It is not run.
    write(joinpath(folder, "publish.jl"), "publish(u) = 10u")
    model, report = import_with("", call("publish"))
    @test model.blocks[2] isa Embody.Subsystem && occursin("run `include(", only(report.notes).message)
    @test occursin("include(", only(last(import_with("", call("publish"); workspace = nothing)).notes).message)
    Base.include(workspace, joinpath(folder, "publish.jl"))
    model, report = import_with("", call("publish"))
    @test isempty(report.notes) && result(model, "f.y") == [10, 20]
    @test result(first(import_with(table, call("publish"))), "f.y") == [-2, -1]

    # What is wrong is told.
    why(functions, name = "sin") = only(last(import_with(functions, call(name))).notes).message
    @test occursin("no function `absent`", why("[functions]\nsin = \"absent\""))
    @test occursin("`other.jl`", why("", "other"))
    for (text, message) in ("[function]" => "`function` is unknown", "functions = 1" => "must be a table", "[functions]\nsin = 1" => "`sin` must be",
        "[functions]\nsin = { outputs = \"y\" }" => "`sin` must be", "[functions" => "importer.toml")
        @test_throws message import_with(text, call("sin"))
    end
end

@testset "state charts give the same results as Simulink, from $file" for file in ("charts.slx", "charts_r2014b.slx")
    model, report = import_simulink(joinpath(FOLDER, file), nothing)
    @test isempty(report.notes)
    out = simulate(model; stop = 10, maxstep = 0.01)
    found = differences(model, out, read_reference("charts.csv")...)
    @test length(found) == 15
    for (signal, difference) in found
        difference < 1e-5 || @info "different from Simulink" signal difference
        @test difference < 1e-5
    end
end

@testset "state charts that are not simple" begin
    item(kind, id = "", name = "", children = []; settings...) =
        Embody.ChartItem(kind, string(id), name, Dict(string(key) => value for (key, value) in settings), children)
    state(id, label, children = []; type = "OR_STATE", more...) = item("state", id, "", children; labelString = label, type, more...)
    arrow(from, to, label = ""; more...) = item("transition"; src = string(from), dst = string(to), labelString = label, more...)
    data(name, scope; more...) = item("data", "", name; scope = scope * "_DATA", more...)
    event(name; trigger = "RISING_EDGE_EVENT", scope = "INPUT_EVENT") = item("event"; name, trigger, scope)
    simple = [state(1, "off/ entry: y = 0;"), state(2, "on_\nen: y = 2; % comment"), arrow("", 1), arrow(1, 2, "go[x > 1]"), arrow(2, 1, "[x < 0] // back"),
        data("x", "INPUT"), data("y", "OUTPUT"), event("go")]
    convert(children; settings...) = Embody.chart_subsystem(Embody.read_simple_chart(item("chart", "", "", children; settings...)), 0.1)
    blocks(result) = Dict(block["name"] => block for block in result["blocks"])
    made = blocks(convert(simple; executeAtInitialization = "1"))
    @test made["go"]["expression"] == "fired == 0 ? state : state == 1 && x > 1 ? 2 : state == 2 && x < 0 ? 1 : state"
    @test made["state_last"]["x0"] == 1 && made["y_value"]["expression"] == "state == 1 ? 0 : state == 2 ? 2 : 0.0"
    made = blocks(convert(simple))
    @test made["state_last"]["x0"] == 0 && occursin("state == 0 ? 1 :", made["go"]["expression"])

    # A name that is used for something else in the formulas.
    renamed = [simple[1:3]; arrow(1, 2, "[last > 1]"); data("last", "INPUT"); simple[7]]
    @test occursin("last_in > 1", blocks(convert(renamed))["state_next"]["expression"])

    without(k) = simple[setdiff(1:end, k)]
    parallel(text, more...) = [item("state", 5, "", simple[1:5]; labelString = "a", type = "AND_STATE", decomposition = "CLUSTER_STATE", executionOrder = "2"),
        item("state", 6; labelString = text, type = "AND_STATE", executionOrder = "3"), simple[6:8]..., data("z", "OUTPUT"), more...]
    for (why, children) in ("`junction`" => [simple; item("junction")], "one start arrow" => without(3), "one start arrow" => [simple; arrow("", 2)],
        "one level deep" => [simple[2:end]; state(1, "off/ en: y = 0", [state(7, "deep")])], "`exit`" => [simple[2:end]; state(1, "off/ exit: y = 0")],
        "not `entry`" => [simple[2:end]; state(1, "off/ during: y = 0")], "simple assignments" => [simple[2:end]; state(1, "off/ y = 0")],
        "simple assignments" => [simple[2:end]; state(1, "off/ entry: y++")], "no simple name" => [simple[2:end]; state(1, "?")],
        "does not set the output `y`" => [simple[2:end]; state(1, "off")], "`x`, which is not an input" => [simple[2:end]; state(1, "off/ en: y = x")],
        "waits for something" => [simple; arrow(1, 2, "other")], "more than an event" => [simple; arrow(1, 2, "go{y = 1}")],
        "waits for something" => [simple; arrow(1, 2, "after[x > 1]")], "more than an event" => [simple; arrow(1, 2, "after(3, sec)")],
        "`y`, which is not an input" => [simple; arrow(1, 2, "[y > 1]")], "condition of its arrow uses `in`" => [simple; arrow(1, 2, "[in(off)]")],
        "from one state to another" => [simple; arrow(1, 9)], "neither an input nor an output" => [simple; data("n", "LOCAL")],
        "`z` is never set" => [simple; data("z", "OUTPUT")], "type `int8`" => [simple; data("z", "OUTPUT"; dataType = "int8")],
        "not a scalar" => [simple; data("v", "INPUT"; size = "3")], "starting value" => [simple; data("z", "OUTPUT"; initialValue = "K")],
        "neither a rising nor" => [without(8); event("go"; trigger = "EITHER_EDGE_EVENT")], "not an input" => [without(8); event("go"; scope = "LOCAL_EVENT")],
        "in C" => [simple; arrow(1, 2, "[x ^ 2 > 1]")], "whole numbers" => [simple; arrow(1, 2, "[x > 1/2]")], "same name" => [simple; state(3, "off/ en: y = 1")],
        "no states" => simple[6:8], "too long" => [simple; fill(arrow(1, 2, "[x > 1]"), 200)])
        @test_throws why convert(children)
    end
    @test_throws "continuous" convert(simple; updateMethod = "CONTINUOUS")
    both(children) = convert(children; decomposition = "SET_CHART", executeAtInitialization = "1")
    @test blocks(both(parallel("b\ndu: z = in(a.on_)*x")))["z_value"]["expression"] == "fired == 0 ? last : (state == 2) * x"
    for (why, text) in ("not one of its states" => "b\ndu: z = in(a.other)", "not `during`" => "b\nen: z = 1", "several places" => "b\ndu: z = 1; y = 2",
        "`w`, which is not an output" => "b\ndu: z = 1; w = 2")
        @test_throws why both(parallel(text))
    end
    early = parallel("b\ndu: z = in(a.on_)")
    early[2].settings["executionOrder"] = "1"
    @test_throws "runs before" both(early)
end

@testset "Simulation Pace" begin
    pace = block(1, "Reference", "pace"; SourceBlock = "aerolibanimutils/Simulation Pace", SampleTime = "0.001",
        inside = "<PortCounts in=\"0\" out=\"1\"/>")
    model, report = import_small(pace, block(2, "Scope"), line(1, "2#in:1"))
    @test only(report.notes).kind == :different && occursin("Real time", only(report.notes).message)
    @test simulate(model; stop = 1)["pace.out"][end] == 0
end

@testset "settings of library blocks" begin
    library(source, inputs; settings...) = import_small(block(1, "Constant"),
        block(2, "Reference", "part"; SourceBlock = source, inside = "<PortCounts in=\"$inputs\" out=\"1\"/>", settings...),
        (line(1, "2#in:$k") for k in 1:inputs)...)
    pid(; inputs = 1, settings...) = library("simulink/Continuous/PID Controller", inputs; settings...)
    model, report = pid(; Controller = "PID", P = "2", I = "3", D = "0.5")
    part = model.blocks[2]
    @test isempty(report.notes) && part isa PID && (part.kp, part.ki, part.kd, part.filter) == (2, 3, 0.5, 100)
    # Settings that are missing in the file have the values of Simulink.
    @test first(pid()).blocks[2].ki == 1 && first(pid(; Controller = "PD")).blocks[2].ki == 0
    # Without limits the output has none, whatever their values.
    @test first(pid(; UpperSaturationLimit = "2")).blocks[2].upper == Inf
    for (settings, why) in (((; UseFilter = "off", D = "1"), "UseFilter"), ((; TrackingMode = "on"), "TrackingMode"),
        ((; LimitIntegrator = "on"), "LimitIntegrator"), ((; ExternalReset = "level"), "ExternalReset"),
        ((; LimitOutput = "on", SatLimitsSource = "external"), "SatLimitsSource"),
        ((; ControllerParametersSource = "external"), "ControllerParametersSource"), ((; P = "[1 2]"), "P"),
        ((; TimeDomain = "Discrete-time", SampleTime = "0.1", IntegratorMethod = "Trapezoidal"), "IntegratorMethod"),
        ((; TimeDomain = "Discrete-time", SampleTime = "0.1", D = "1"), "FilterMethod"),
        ((; TimeDomain = "Discrete-time", SampleTime = "0.1", LimitOutput = "on", AntiWindupMode = "back-calculation", Kb = "20"), "Kb|gain"))
        notes = last(pid(; settings...)).notes
        @test any(note -> note.kind == :missing && occursin(Regex(why), note.message), notes)
    end
    # Back-calculation changes an integral in Simulink, even if its gain is 0.
    windup = (; LimitOutput = "on", AntiWindupMode = "back-calculation", I = "0")
    model, report = pid(; windup..., Kb = "3", UpperSaturationLimit = "2")
    @test isempty(report.notes) && Embody.has_integral(model.blocks[2]) && model.blocks[2].tracking == 3
    @test first(pid(; LimitOutput = "on", AntiWindupMode = "back-calculation", Kb = "0")).blocks[2].anti_windup == "none"

    notes = last(library("dspsigops/Sample and Hold", 1; latchinput = "on")).notes
    @test any(note -> note.kind == :missing && occursin("latchinput", note.message), notes)
    # `const` is a word of Julia, so it needs `var`.
    model, _ = library("simulink/Logic and Bit Operations/Compare To Constant", 1; relop = "~=", var"const" = "2")
    @test model.blocks[2].expression == "a != 2"
end

@testset "expressions of MATLAB" begin
    for (matlab, here) in ("2" => "2", ".5e-3" => "0.0005", "1d3" => "1000", "Kp" => "Kp",
        "Kp*[1 2 3]" => "Kp * [1, 2, 3]", "[1 -2; 3 4]" => "[1, -2; 3, 4]", "[a -b]" => "[a, -b]",
        "[a - b]" => "[a - b]", "[a, b\n c, d]" => "[a, b; c, d]", "2^3^2" => "(2^3)^2",
        "2^-1" => "2^(-1)", "-2^2" => "-2^2", "a~=b" => "a != b", "~a" => "!a", "inf" => "Inf",
        "2.*x" => "2 .* x", "[1 2]'" => "[1, 2]'", "x(2)" => "x[2]", "sin(pi/4)" => "sin(pi / 4)",
        "1 % one" => "1", "a - (b - c)" => "a - (b - c)")
        @test translate_matlab(matlab) == here
    end
    for text in ("", "1 +", "[1 2]'*[1 2]", "[1 2", "eye(3)", "'text'", "[]", "1:3", "a.b", "sin(1, 2)", "begin")
        @test_throws ArgumentError translate_matlab(text)
    end
    @test_throws "`zeros`" translate_matlab("zeros(2)")
end

@testset "a model of a few blocks" begin
    parts = (block(1, "Step", "Set point"; Time = "0", SampleTime = "0", Position = "[40, 40, 70, 70]"),
        block(2, "Gain", "1st gain"; Gain = "2*Kp", Position = "[200, 40, 230, 70]", BlockMirror = "on"),
        block(3, "Gain", "1st  gain"; Gain = "Kp"), block(4, "Terminator"),
        line(1, "2#in:1"), line(2, "3#in:1"), line(3, "4#in:1"))
    model, report = import_small(parts...; Kp = 3)
    @test model.names == ["Set_point", "b_1st_gain", "b_1st_gain_2"]
    @test report.converted == 3 && isempty(report.notes)
    @test occursin("Everything was converted", sprint(show, MIME("text/plain"), report))
    @test simulate(model; stop = 1)["b_1st_gain_2.out"][end] == 18

    # Expressions, variables and positions are kept in the file.
    path = tempname() * ".toml"
    save_model(path, model)
    saved = Embody.TOML.parsefile(path)
    @test saved["variables"] == Dict("Kp" => 3)
    @test saved["blocks"][2]["k"] == Dict("expr" => "2 * Kp")
    @test saved["blocks"][3]["k"] == Dict("param" => "Kp")
    @test saved["layout"]["b_1st_gain"]["flipped"]
    @test saved["layout"]["Set_point"]["x"] < saved["layout"]["b_1st_gain"]["x"]
    @test simulate(path; stop = 1, parameters = (Kp = 1,))["b_1st_gain_2.out"][end] == 2

    # Low constants in a column stay low, and do not overlap.
    low(k, top) = block(k, "Constant", "c$k"; Position = "[125, $top, 175, $(top + 16)]")
    model, _ = import_small(low(1, 42), low(2, 62), low(3, 87), block(4, "Constant", "c4"; Position = "[125, 120, 155, 150]"))
    save_model(path, model)
    places = Embody.TOML.parsefile(path)["layout"]
    @test [places["c$k"]["height"] for k in 1:3] == [20, 20, 20] && !haskey(places["c4"], "height")
    @test [places["c$k"]["y"] for k in 1:3] == [70, 100, 130]

    # All missing variables are named at once, with a block that uses each.
    err = try import_small(block(1, "Constant", "a"; Value = "A1"), block(2, "Constant", "b"; Value = "B1")) catch e e end
    @test err isa ArgumentError && occursin("`A1`, used by block `a`", err.msg) && occursin("`B1`", err.msg)
    @test_throws "`Kp`" import_small(parts...; Kp = "3")
end

@testset "blocks that cannot be converted" begin
    ports = "<PortCounts in=\"2\" out=\"1\"/>"
    model, report = import_small(block(1, "Constant"; Value = "[1 2 3]"),
        block(2, "S-Function", "wind field"; inside = ports), block(3, "Scope"),
        line(1, "2#in:1"), line(1, "2#in:2"), line(2, "3#in:1"))
    note = only(report.notes)
    @test (note.block, note.type, note.kind, note.name) == ("wind field", "S-Function", :missing, "wind_field")
    @test occursin("wind field", sprint(show, MIME("text/plain"), report))
    hole = model.blocks[2]
    @test [port.size for port in Embody.inports(hole)] == [(3,), (3,)]
    @test length(Embody.outports(hole)) == 1
    @test_throws "unconnected" simulate(model; stop = 1)
    fill_holes!(model)
    @test simulate(model; stop = 1)["Scope.in"][end] == 0

    # Each setting that would give other results without a word is refused, with the reason.
    for (type, settings, why) in (
        ("ZeroOrderHold", (; SampleTime = "[1 0.1]"), "offset"),
        ("DiscreteIntegrator", (; SampleTime = "0.1", InitialConditionSource = "external"), "InitialConditionSource"),
        ("DiscreteIntegrator", (; SampleTime = "0.1", ExternalReset = "sampled level"), "ExternalReset"),
        ("MultiPortSwitch", (; DataPortOrder = "Specify indices"), "DataPortOrder"),
        ("Math", (; Operator = "conj"), "conj"), ("Reference", (; SourceBlock = "simulink/PID"), "simulink/PID"),
        ("DiscretePulseGenerator", (; PulseType = "Time based", PhaseDelay = "1"), "phase delay"))
        refused = last(import_small(block(1, type; settings...))).notes
        @test only(refused).kind == :missing && occursin(why, only(refused).message)
    end
    # What only differs a little is converted, with a remark.
    remarks = last(import_small(block(1, "Clock"), block(2, "Gain"; SampleTime = "[0.1 0.05]", OutDataTypeStr = "int16"),
        line(1, "2#in:1"))).notes
    @test length(remarks) == 2 && all(note -> note.kind == :different, remarks)
    # Formulas keep their variables, unless a name has another meaning here.
    model, report = import_small(block(1, "Constant"; Value = "[1 2]"),
        block(2, "Fcn", "f"; Expr = "K*u(1) + G(2) + t"), line(1, "2#in:1"),
        block(3, "Gain", "g"; Gain = "G"), line(3, "4#in:1"), block(4, "Scope"),
        block(5, "Constant", "one"), line(5, "3#in:1"),
        block(6, "Switch", "s"; Criteria = "u2 &gt; Threshold", Threshold = "K/2"),
        block(7, "Switch", "other"; Criteria = "u2 &gt; Threshold", Threshold = "a");
        K = 3, G = [2, -3], t = 4, a = 5)
    of(name) = model.blocks[model.numbers[name]].expression
    @test of("f") == "K * u[1] + G[2] + 4" && of("g") == "G[1] * u; G[2] * u"
    @test of("s") == "b > (K / 2) ? a : c" && of("other") == "b > 5 ? a : c"
    remarks = [note.block for note in report.notes if occursin("number", note.message)]
    @test sort(remarks) == ["f", "other"]
    @test model.drawing.document["variables"] == Dict("K" => 3, "G" => [2, -3])
    # A Boolean control signal makes Simulink ignore the threshold, also behind other blocks.
    function switch(source, criteria, threshold)
        model, report = import_small(source, block(2, "UnitDelay"; SampleTime = "0.1"), line(1, "2#in:1"),
            block(3, "Switch", "s"; Criteria = criteria, Threshold = threshold), line(2, "3#in:2"))
        part = model.blocks[model.numbers["s"]]
        return part isa Embody.Switch ? part.threshold : part.expression, any(note -> occursin("Boolean", note.message), report.notes)
    end
    logic, number = block(1, "Logic"; Operator = "NOT"), block(1, "Constant")
    @test switch(logic, "u2 &gt;= Threshold", "0") == (0.5, false)
    @test switch(logic, "u2 &gt; Threshold", "1") == (0.5, false)
    @test switch(logic, "u2 &gt;= Threshold", "1") == (1, false)
    @test switch(number, "u2 &gt;= Threshold", "0") == (0, false)
    @test switch(block(1, "Constant"; Value = "true"), "u2 &gt;= Threshold", "0") == (0.5, false)
    @test switch(block(1, "Logic"; Operator = "NOT", OutDataTypeStr = "uint8"), "u2 &gt;= Threshold", "0") == (0, false)
    unknown = block(1, "S-Function"; inside = "<PortCounts in=\"0\" out=\"1\"/>")
    @test switch(unknown, "u2 &gt;= Threshold", "0") == (0, true)
    @test switch(unknown, "u2 &gt;= Threshold", "0.5") == (0.5, false)
    # An open input gets 0, as in Simulink.
    model, report = import_small(block(1, "Gain"))
    @test model.names == ["Gain", "Gain_zero"] && occursin("not connected", only(report.notes).message)

    # One constant serves all open inputs. It stands beside them, and not on top of another block.
    function zeros_of(others...; mirror = "off")
        sum = block(1, "Sum"; Inputs = "++++", Position = "[400, 100, 430, 160]", BlockMirror = mirror, inside = "<PortCounts in=\"4\" out=\"1\"/>")
        model, report = import_small(sum, block(2, "Constant", "one"; Position = "[40, 100, 70, 130]"), line(2, "1#in:1"), others...)
        path = tempname() * ".toml"
        save_model(path, model)
        @test count(startswith("Sum_zero"), model.names) == 1 && length(report.notes) == 3
        @test simulate(model; stop = 1)["Sum.out"][end] == 1
        file = Embody.TOML.parsefile(path)
        @test [wire["to"] for wire in file["connections"] if wire["from"] == "Sum_zero.out"] == ["Sum.in2", "Sum.in3", "Sum.in4"]
        return file["layout"]
    end
    places = zeros_of()
    at, target = places["Sum_zero"], places["Sum"]
    @test at["height"] == 20 && at["y"] + 10 == target["y"] + 50 && at["x"] == target["x"] - 80      # the middle one of the three
    at, target = (places = zeros_of(; mirror = "on"); (places["Sum_zero"], places["Sum"]))
    @test at["flipped"] && at["x"] == target["x"] + 80
    path = tempname() * ".toml"
    save_model(path, first(import_small(block(1, "Outport", "long_name"; Position = "[200, 100, 230, 114]"))))
    places = Embody.TOML.parsefile(path)["layout"]
    @test places["long_name_zero"]["y"] == places["long_name"]["y"]             # so that the wire is straight
    places = zeros_of(block(3, "Constant", "in the way"; Position = "[330, 115, 360, 145]"))
    at, other = places["Sum_zero"], places["in_the_way"]
    @test at["x"] + 40 <= other["x"] || at["y"] + 20 <= other["y"] || at["y"] >= other["y"] + 40
end

# The sample times that the importer works out, by the name of each block.
function sample_times(path; variables...)
    given = Dict{String, Any}(string(name) => value for (name, value) in pairs(variables))
    im = Embody.SimulinkImporter(Embody.read_simulink(path), given, nothing)
    times, found = Embody.work_out_times(im), Dict{String, Any}()
    function visit(system, path)
        for block in system.blocks
            haskey(times, block.settings) && (found[path * block.name] = times[block.settings])
            block.inner === nothing || visit(block.inner, path * block.name * "/")
        end
    end
    visit(im.file.top, "")
    return found
end

@testset "the same sample times as Simulink, from $file" for file in ("times_variable", "times_fixed")
    found, compared = sample_times(joinpath(FOLDER, "$file.slx"); T = 0.35), 0
    for line in readlines(joinpath(FOLDER, "$file.csv"))
        name, kind, period = split(line, ',')
        haskey(found, name) || continue         # it only passes on signals
        time = found[name]
        same = string(time.kind) == kind && (kind != "discrete" || Float64(time.period) ≈ parse(Float64, period))
        same || @info "different from Simulink" name kind period time
        @test same
        compared += 1
    end
    @test compared >= 35
end

@testset "inherited sample times" begin
    hold(id, name, time) = block(id, "ZeroOrderHold", name; SampleTime = time)
    delay(id, name = "delay") = block(id, "UnitDelay", name; SampleTime = "-1")
    sine(id, name = "sine"; time = "0") = block(id, "Sin", name; SampleTime = time)
    period(model, name = "delay") = Float64(model.blocks[model.numbers[name]].rate.period)

    # The expression is kept, so the block still follows the variable.
    parts = (sine(1), hold(2, "hold", "2*T"), block(3, "Gain"), delay(4), line(1, "2#in:1"), line(2, "3#in:1"), line(3, "4#in:1"))
    model, report = import_small(parts...; T = 0.1)
    @test isempty(report.notes) && period(model) == 0.2
    @test model.drawing.document["blocks"][4]["period"] == Dict("expr" => "2 * T")
    out = simulate(model; stop = 1)
    @test out["delay.out"][end] ≈ sin(0.8) atol = 1e-6
    @test_throws "`T`" import_small(parts...)

    # Behind a continuous signal, it depends on the whole model, and the report says so.
    model, report = import_small(sine(1), delay(2), hold(3, "a", "0.3"), hold(4, "b", "0.2"),
        line(1, "2#in:1"), line(1, "3#in:1"), line(1, "4#in:1"))
    @test period(model) == 0.1 && occursin("0.1 s", only(report.notes).message) && only(report.notes).kind == :different
    # A variable that only matters for this is asked for as well, but not without need.
    base = (sine(1), delay(2), line(1, "2#in:1"), line(1, "3#in:1"))
    @test_throws "`T`" import_small(base..., block(3, "Gain"; SampleTime = "T"))
    @test_throws "`T`" import_small(sine(1), block(3, "Gain"; SampleTime = "T"), line(1, "3#in:1"))
    @test import_small(block(1, "Constant"), block(3, "Gain"; SampleTime = "T"), line(1, "3#in:1")) isa Tuple
    # A block that may have a sample time is named.
    unknown = block(3, "S-Function", "code"; inside = "<PortCounts in=\"1\" out=\"1\"/>")
    notes = last(import_small(base..., unknown)).notes
    @test any(note -> note.block == "delay" && occursin("`code`", note.message), notes)

    # What cannot be known is refused.
    for (parts, why) in (
        ((base[1], unknown, delay(2), line(1, "3#in:1"), line(3, "2#in:1")), "`code` is not converted"),
        ((sine(1), hold(3, "hold", "[0.2 0.1]"), delay(2), line(1, "3#in:1"), line(3, "2#in:1")), "offset"),
        ((block(1, "Constant"), delay(2), line(1, "2#in:1"), hold(3, "a", "0.3"), hold(4, "b", "0.2")), "several sample times"),
        ((sine(1), hold(3, "a", "0.3"), hold(4, "b", "0.2"), block(5, "Mux"; Inputs = "2"), block(6, "Demux"; Outputs = "2"), delay(2),
            line(1, "3#in:1"), line(1, "4#in:1"), line(3, "5#in:1"), line(4, "5#in:2"), line(5, "6#in:1"), line(6, "2#in:1")), "splits"))
        notes = last(import_small(parts...)).notes
        @test any(note -> note.block == "delay" && note.kind == :missing && occursin(why, note.message), notes)
    end

    # A source gets the sample time of its users.
    model, report = import_small(sine(1; time = "-1"), hold(2, "hold", "0.2"), line(1, "2#in:1"))
    @test isempty(report.notes) && period(model, "sine_hold") == 0.2
    # Library blocks pass on sample times too.
    compare = block(3, "Reference", "compare"; SourceBlock = "simulink/Logic and Bit Operations/Compare\nTo Constant")
    model, _ = import_small(sine(1), hold(2, "hold", "0.2"), compare, delay(4), line(1, "2#in:1"), line(2, "3#in:1"), line(3, "4#in:1"))
    @test period(model) == 0.2
    # A PID controller keeps its settings in a part of its own.
    pid(domain) = block(3, "Reference", "pid"; SourceBlock = "simulink/Continuous/PID Controller",
        inside = "<InstanceData><P Name=\"TimeDomain\">$domain</P><P Name=\"SampleTime\">-1</P></InstanceData>")
    for (domain, expected) in ("Continuous-time" => 0.1, "Discrete-time" => 0.2)
        model, _ = import_small(sine(1), hold(2, "hold", "0.2"), hold(5, "other", "0.3"), pid(domain), delay(4),
            line(1, "2#in:1"), line(1, "5#in:1"), line(2, "3#in:1"), line(3, "4#in:1"))
        @test period(model) == expected
    end
end

@testset "subsystems" begin
    inner = "<System>" * block(4, "Outport", "y") * block(5, "Inport", "second"; Port = "2") * block(6, "Inport", "first") *
            block(7, "Sum"; Inputs = "+-") * line(6, "7#in:1") * line(5, "7#in:2") * line(7, "4#in:1") * "</System>"
    outside = (block(1, "Constant", "a"; Value = "5"), block(2, "Constant", "b"; Value = "[1 2]"),
        line(1, "3#in:1"), line(2, "3#in:2"))
    model, report = import_small(outside..., block(3, "SubSystem", "difference"; inside = inner))
    @test isempty(report.notes) && report.converted == 7
    @test simulate(model; stop = 1)["difference.y"][end, :] == [4, 3]

    # The same with the subsystem in a file of its own.
    split_model = write_slx("simulink/blockdiagram.xml" => "<ModelInformation><Model><System Ref=\"system_root\"/></Model></ModelInformation>",
        "simulink/systems/system_root.xml" => "<System>$(join(outside))$(block(3, "SubSystem", "difference"; inside = "<System Ref=\"system_3\"/>"))</System>",
        "simulink/systems/system_3.xml" => inner)
    @test document(first(import_simulink(split_model, nothing)))["blocks"] == document(model)["blocks"]

    for (type, settings) in (("EnablePort", (;)), ("TriggerPort", (;)))
        special = replace(inner, "</System>" => block(8, type; settings...) * "</System>")
        _, report = import_small(outside..., block(3, "SubSystem", "difference"; inside = special))
        @test occursin(type, only(report.notes).message)
    end
end

@testset "blocks with a sample time give the same results as Simulink" begin
    model, report = import_simulink(joinpath(FOLDER, "sampled.slx"), nothing; T = 0.05)
    @test isempty(report.notes)
    # Only where the inputs may change in between: not at `second`, which gets its input from `gain`.
    holds = filter(endswith("_hold"), model.names)
    @test sort(holds) == ["gain_hold", "limit_hold", "loop_hold", "product_hold", "sine_hold", "sine_of_user_hold", "step_hold",
        "two_rates_hold", "vector_hold"]
    @test "square_hold" in model.blocks[model.numbers["part"]].model.names
    for options in ((reltol = 1e-8, abstol = 1e-9, maxstep = 0.01), (method = "rk4", step = 0.005))
        found = differences(model, simulate(model; stop = 5, options...), read_reference("sampled.csv")...)
        @test length(found) == 18
        for (signal, difference) in found
            difference < 2e-3 || @info "different from Simulink" signal difference
            @test difference < 2e-3
        end
    end
end

@testset "holds for blocks with a sample time" begin
    clock = block(1, "Clock")
    gain(id, name; settings...) = block(id, "Gain", name; settings...)
    # One hold serves all users, and keeps the variable and the name of the signal.
    named = "<Line><P Name=\"Name\">speed</P><P Name=\"Src\">2#out:1</P><P Name=\"Dst\">3#in:1</P></Line>"
    model, report = import_small(clock, gain(2, "a"; SampleTime = "2*T", Position = "[100, 100, 130, 130]", BlockMirror = "on"),
        gain(3, "b"), gain(4, "c"), line(1, "2#in:1"), named, line(2, "4#in:1"); T = 0.1)
    @test isempty(report.notes) && model.names == ["Clock", "a", "b", "c", "a_hold"]
    drawing = model.drawing.document
    @test drawing["blocks"][5]["period"] == Dict("expr" => "2 * T") && drawing["variables"]["T"] == 0.1
    @test drawing["layout"]["a_hold"]["flipped"] && drawing["layout"]["a_hold"]["x"] < drawing["layout"]["a"]["x"]
    @test simulate(model; stop = 0.5)["speed"][end] == 0.4
    # An output that nothing uses needs none.
    @test first(import_small(clock, gain(2, "a"; SampleTime = "0.1"), line(1, "2#in:1"))).names == ["Clock", "a"]

    # A hold at the output would not be the same for a block with a memory, and none has an offset. The report says so.
    relay(time) = block(2, "Relay", "x"; OnSwitchValue = "1", OffSwitchValue = "0.5", SampleTime = time)
    for (part, text) in ((relay("0.1"), "every `0.1`"), (gain(2, "x"; SampleTime = "[0.1 0.05]"), "every `[0.1 0.05]`"))
        model, report = import_small(clock, part, gain(3, "b"), line(1, "2#in:1"), line(2, "3#in:1"))
        @test length(model.names) == 3 && occursin(text, only(report.notes).message) && only(report.notes).block == "x"
    end
    # So what follows such a relay needs one.
    model, _ = import_small(clock, relay("0.1"), gain(3, "b"; SampleTime = "0.1"), gain(4, "c"),
        line(1, "2#in:1"), line(2, "3#in:1"), line(3, "4#in:1"))
    @test "b_hold" in model.names
end

# The hexadecimal digits of a file, as the page of the editor sends them.
hex(path) = bytes2hex(read(path))

@testset "import in the editor" begin
    workspace = Module(:Workspace)
    session = Embody.start_editor(; workspace)
    function call(name, content, variables = Dict(); action = "import", more...)
        body = Dict("token" => session.token, "name" => name, "content" => content, "variables" => variables, more...)
        answer = HTTP.post("http://127.0.0.1:$(HTTP.port(session.server))/api/$action", [], JSON.json(body); status_exception = false)
        return answer.status, JSON.parse(String(answer.body); dicttype = Dict{String, Any})
    end
    try
        inner = "<System>" * block(4, "Inport", "in") * block(5, "S-Function", "wind field") * "</System>"
        content = hex(small_model(block(1, "StateSpace", "plant"; A = "A1", B = "B1", C = "C1", D = "0") *
                                  block(2, "Gain", "last gain"; Gain = "K*G") *
                                  block(3, "SubSystem", "the air"; inside = inner)))
        # A block with several variables names them all.
        status, answer = call("a.slx", content)
        @test status == 200 && [x["name"] for x in answer["absent"]] == ["A1", "B1", "C1", "G", "K"]
        @test answer["absent"][1]["block"] == "plant"

        # Values as in MATLAB. One is from the Julia workspace, because its box is empty.
        Core.eval(workspace, :(G = 4))
        values = Dict("A1" => "[0 1; -2 -3]", "B1" => "[0;1]", "C1" => "[1 0]", "K" => "2*pi", "G" => " ")
        status, answer = call("a.slx", content, values)
        document = answer["document"]
        @test status == 200 && document["name"] == "a"
        @test document["variables"]["G"] == 4 && document["variables"]["K"] ≈ 2π
        @test document["variables"]["A1"] == [[0, 1], [-2, -3]]
        hole = only(filter(note -> note["missing"], answer["notes"]))
        @test hole["block"] == "the air/wind field" && hole["name"] == "the_air/wind_field"
        @test Embody.parse_document(Embody.format_document(document))["blocks"][2]["name"] == "last_gain"

        status, answer = call("a.slx", content, merge(values, Dict("K" => "ones(2)")))
        @test status == 400 && occursin("`K`", answer["error"]) && occursin("ones", answer["error"])
        # Values from a script use those that were typed, and those of the Julia workspace.
        status, answer = call("", "", Dict("K" => "2"); action = "read_parameters", :text => "a = K*G; b = [1 2; 3 4]; c = d;")
        @test status == 200 && answer["values"] == Dict("a" => "8", "b" => "[1.0, 2.0; 3.0, 4.0]")
        @test occursin("`d`", answer["unclear"]["c"]) && isempty(answer["unused"])
        # The files beside the model are used if it is in the current folder of Julia, and there is only one.
        Core.eval(workspace, :(double(u) = 2u))
        sent = hex(small_model(block(1, "Constant") * block(2, "MATLABFcn", "f"; MATLABFcn = "other") * line(1, "2#in:1")))
        mktempdir() do folder
            cd(folder) do
                @test occursin("did not find the folder", only(call("b.slx", sent)[2]["notes"])["message"])
                inside = mkdir(joinpath(folder, "models"))
                write(joinpath(inside, "b.slx"), hex2bytes(sent))
                write(joinpath(inside, "importer.toml"), "[functions]\nother = \"double\"")
                status, answer = call("b.slx", sent)
                @test isempty(answer["notes"]) && answer["document"]["blocks"][2]["function"] == "double"
                write(joinpath(folder, "b.slx"), hex2bytes(sent))
                @test occursin("did not find the folder", only(call("b.slx", sent)[2]["notes"])["message"])
            end
        end
        @test call("a.mdl", content)[1] == 400
        @test call("a.slx", "zz")[1] == 400
        @test occursin("not a ZIP", call("a.slx", "00ff")[2]["error"])
    finally
        close(session)
    end
end

@testset "values from a MATLAB script" begin
    read_script(text; given...) = Embody.read_parameters(text, name -> get(given, Symbol(name), Embody.NotDefined()))
    script = """
    % The winch
    clc; clear all
    RATIO = 6.2; RADIUS = 0.323 / 2.0;     % 'a comment' with = signs
    iff = 1, end1 = 2;
    SPEED = 1500/60 * 2 ...  goes on
        * pi;
    %{
    RATIO = 7;
    %}
    A = [0 1            % rows on lines
        -4, -K];
    b = [1; 2]; c = b' + [1 1];
    name = 'x; y = 3 % no comment'; f = zeros(2);
    if RATIO > 6 && ~(K == 1), gain = 10; elseif K, gain = 20; else, gain = 30; end
    old = 1; old = unknown + 1; new = old * 2;
    if MODE == 1
        late = 1;
        if K > 0, inner = 1; end
    else
        late = 2;
    end
    after = 5;
    for k = 1:3, after = after * 2; end
    part = 1; part(2) = 3; s.a = 4; [p, q] = size(A);
    load('data.mat')
    outer = b' * b;
    last = SPEED;
    """
    found = read_script(script; K = 2)
    @test found.values["RATIO"] == 6.2 && found.values["RADIUS"] == 0.1615 && found.values["SPEED"] ≈ 50π
    @test (found.values["iff"], found.values["end1"], found.values["gain"]) == (1, 2, 10)
    @test found.values["A"] == [0 1; -4 -2] && found.values["b"] == [1, 2] && found.values["last"] ≈ 50π
    # Nothing is given that is not certain.
    for (name, why) in ("name" => "text", "f" => "zeros", "old" => "`unknown`", "new" => "`old`", "late" => "`MODE`",
        "inner" => "`MODE`", "after" => "`for`", "part" => "only a part", "s" => "only a part", "p" => "several",
        "q" => "several", "outer" => "transposed")
        @test !haskey(found.values, name) && occursin(why, found.unclear[name])
    end
    @test found.unused == [findfirst(contains("load"), split(script, '\n'))]
    found = read_script(script; K = 2, MODE = 3)
    @test found.values["late"] == 2 && !haskey(found.values, "inner")

    @test read_script("a = 1;\r\nif a, return, end\r\na = 2;").values["a"] == 1
    @test isempty(read_script("a = 1; if b, return, end, a = 2;").values)
    @test read_script("").values == Dict()
    @test_throws "function" read_script("function y = f(x)\ny = x;\nend")
    @test_throws "no `end`" read_script("if 1, a = 2;")
    @test_throws "not closed" read_script("a = [1 2")
    for value in (3, -0.1, 1e-7, [1, -2.5], [1.5 2; -3 4])
        text = Embody.matlab_text(value)
        @test read_script("x = $text").values["x"] == value
    end
end

@testset "files that are not models" begin
    @test_throws "no file" import_simulink("does_not_exist.slx")
    old = tempname() * ".mdl"
    write(old, "Model {}")
    @test_throws "save it as `.slx`" import_simulink(old)
    text = tempname() * ".slx"
    write(text, "no archive")
    @test_throws "not a ZIP archive" import_simulink(text)
    @test_throws "not a Simulink model" import_simulink(write_slx("simulink/other.xml" => "<a/>"))
    @test_throws "damaged" import_simulink(write_slx("simulink/blockdiagram.xml" => "<a><b>"))
    @test_throws "incomplete" import_simulink(write_slx(
        "simulink/blockdiagram.xml" => "<ModelInformation><Model><System Ref=\"system_root\"/></Model></ModelInformation>"))
    @test_throws "contains itself" import_simulink(write_slx(
        "simulink/blockdiagram.xml" => "<ModelInformation><Model><System Ref=\"a\"/></Model></ModelInformation>",
        "simulink/systems/a.xml" => "<System>$(block(1, "SubSystem"; inside = "<System Ref=\"a\"/>"))</System>"))
end

end
