# Blocks from the library of Simulink® that are subsystems with a mask there. The file has only their settings and
# where they come from, such as "simulink/Continuous/PID Controller", which takes the place of their type here.

library_source(block) = block.type == "Reference" ? plain_text(get(block.settings, "SourceBlock", "")) : ""

# The same block with that source as its type, if it can be converted.
function library_block(block)
    get(block.settings, "SFBlockType", "NONE") == "MATLAB Function" && return with_type(block, "MATLAB Function")
    get(block.settings, "SFBlockType", "NONE") == "Chart" && return with_type(block, CHART)
    source = library_source(block)
    haskey(SIMULINK_BLOCKS, source) || return block
    return with_type(block, source)
end
with_type(block, type) = SimulinkBlock(type, block.name, block.id, block.settings, block.ports, block.inner, block.has_mask)

# A subsystem of blocks, each a name, an entry, and its place in columns and rows.
function small_subsystem(parts, connections; settings...)
    blocks = [merge(part, Dict("name" => name)) for (name, part, _, _) in parts]
    layout = Dict{String, Any}(name => Dict{String, Any}("x" => 120 * column - 80, "y" => 80 * row - 40)
        for (name, _, column, row) in parts)
    wires = [Dict{String, Any}("from" => from, "to" => to) for (from, to) in connections]
    return entry("Subsystem"; blocks, connections = wires, layout, settings...)
end

function convert_comparison_to(c, setting_name)
    operator = text_of(c, "relop")
    operator == "~=" && (operator = "!=")
    setting_name === nothing && return formula(c, a -> "$a $operator 0")
    value = as_signal(value_of(c, setting_name))
    value isa AbstractMatrix && throw(ArgumentError("it compares with a matrix"))
    if value isa Real
        constant = in_formula(c, setting_name, ["a"])
        return formula(c, a -> "$a $operator $constant")
    end
    size, constants = only(c.sizes), elements_in_formula(c, setting_name, ["a"])
    size == () || size == (length(value),) ||
        throw(ArgumentError("its input and its constant have different sizes"))
    return entry("Formula"; inputs = size == () ? "a" : "a[$(length(value))]",
        expression = join(("a$(size == () ? "" : "[$k]") $operator $constant" for (k, constant) in enumerate(constants)), "; "))
end

# What a subsystem that has never run gives is 0 here. Another value comes from a constant until it has.
function first_value(hold, output, value, size)
    parts = [("first", entry("Constant"; value), 3, 3), ("choose", entry("Switch"; threshold = 0.5, size = size_setting(size)), 4, 2)]
    return parts, ["$hold.$output" => "choose.in1", "$hold.ran" => "choose.control", "first.out" => "choose.in2"]
end
ran_parts() = [("one", entry("Constant"; value = 1.0), 2, 2), ("ran", entry("Outport"), 3, 2)]

function convert_sample_and_hold(c)
    need(c, "latchinput", "off")
    edges = Dict("Rising edge" => "rising", "Falling edge" => "falling", "Either edge" => "either")
    need(c, "trig", keys(edges)...)
    runs, size = edges[text_of(c, "trig")], only(c.sizes)
    port(type) = entry(type; size = size_setting(size))
    parts, wires = [("in", port("Inport"), 1, 1), ("out", port("Outport"), 3, 1)], ["in.out" => "out.in"]
    all(iszero, value_of(c, "initCond")) && return small_subsystem(parts, wires; runs)
    hold = small_subsystem([parts; ran_parts()], [wires; "one.out" => "ran.in"]; runs)
    choice, choice_wires = first_value("hold", "out", sized_setting(c, "initCond"), size)
    return small_subsystem([("in", port("Inport"), 1, 1); ("trigger", entry("Inport"), 1, 2); ("hold", hold, 2, 1); choice;
            ("out", port("Outport"), 5, 2)],
        ["in.out" => "hold.in"; "trigger.out" => "hold.trigger"; choice_wires; "choose.out" => "out.in"])
end

# It remembers its output while both inputs are off. Both on gives 0 at both outputs.
function convert_flip_flop(c)
    all(==(()), c.sizes) || throw(ArgumentError("its input is a vector"))
    starts_on = scalar(c, "initial_condition") != 0
    inside = [("s", entry("Inport"), 1, 1), ("r", entry("Inport"), 1, 2),
        ("set", entry("Formula"; expression = "s != 0 && r == 0", inputs = "s, r"), 2, 1), ("q", entry("Outport"), 3, 1)]
    wires = ["s.out" => "set.s", "r.out" => "set.r", "set.out" => "q.in"]
    hold = small_subsystem(starts_on ? [inside; ran_parts()] : inside,
        starts_on ? [wires; "one.out" => "ran.in"] : wires; runs = "enabled")
    parts, choice_wires = starts_on ? first_value("hold", "q", 1.0, ()) : ([], [])
    q = starts_on ? "choose.out" : "hold.q"
    return small_subsystem([("S", entry("Inport"), 1, 1); ("R", entry("Inport"), 1, 2);
            ("any", entry("Formula"; expression = "s != 0 || r != 0", inputs = "s, r"), 2, 3); ("hold", hold, 3, 1); parts;
            ("not", entry("Formula"; expression = "q == 0 && (s == 0 || r == 0)", inputs = "q, s, r"), 5, 3);
            ("Q", entry("Outport"), 6, 1); ("notQ", entry("Outport"), 6, 3)],
        ["S.out" => "any.s"; "R.out" => "any.r"; "S.out" => "hold.s"; "R.out" => "hold.r"; "any.out" => "hold.enable";
            choice_wires; q => "Q.in"; q => "not.q"; "S.out" => "not.s"; "R.out" => "not.r"; "not.out" => "notQ.in"])
end

function convert_pid(c)
    kind, sampled = text_of(c, "Controller"), startswith(text_of(c, "TimeDomain"), "Discrete")
    need(c, "Controller", "PID", "PI", "PD", "P", "I")
    need(c, "Form", "Parallel", "Ideal")
    need(c, "ControllerParametersSource", "internal")
    need(c, "TrackingMode", "off")
    need(c, "UseExternalDerivativeSource", "off")
    for (name, value) in c.block.settings
        occursin(r"DataTypeStr$", name) && occursin(r"int\d|fixdt|single|half", value) &&
            throw(ArgumentError("its setting `$name` is `$value`"))
    end
    uses(part) = occursin(part, kind)
    function gain(name)
        scalar(c, name)
        ideal = is_set(c, "Form", "Ideal") && uses('P') && name != "P"
        return ideal ? written(c, "($(translated(c, "P"))) * ($(translated(c, name)))") : setting(c, name)
    end
    settings = Dict{Symbol, Any}(:Kp => uses('P') ? gain("P") : 0.0, :size => size_setting(first(c.sizes)))
    sampled && (settings[:period] = period_setting(c))
    if uses('I')
        need(c, "LimitIntegrator", "off")
        sampled && need(c, "IntegratorMethod", "Forward Euler")
        settings[:Ki] = gain("I")
    end
    if uses('D')
        need(c, "UseFilter", "on")
        # With a gain of 0 the filter does nothing, so its method does not matter.
        sampled && scalar(c, "D") != 0 && need(c, "FilterMethod", "Backward Euler")
        scalar(c, "N")
        settings[:Kd], settings[:filter] = gain("D"), setting(c, "N")
    end
    if is_set(c, "LimitOutput", "on")
        need(c, "SatLimitsSource", "internal")
        settings[:lower], settings[:upper] = setting(c, "LowerSaturationLimit"), setting(c, "UpperSaturationLimit")
        settings[:anti_windup] = uses('I') ? anti_windup!(c, settings, sampled) : "none"
    end
    if uses('I') || uses('D')
        need(c, "ExternalReset", RESETS...)
        settings[:reset] = text_of(c, "ExternalReset")
        need(c, "InitialConditionSource", "internal", "external")
        if is_set(c, "InitialConditionSource", "external")
            settings[:start_inputs] = !uses('D') ? "integral" : !uses('I') ? "filter" : "both"
        else
            for (part, name, key) in (('I', "InitialConditionForIntegrator", :x0), ('D', "InitialConditionForFilter", :filter_x0))
                uses(part) || continue
                scalar(c, name)
                settings[key] = setting(c, name)
            end
        end
    end
    return entry("PID"; settings...)
end

function anti_windup!(c, settings, sampled)
    method = text_of(c, "AntiWindupMode")
    need(c, "AntiWindupMode", ANTI_WINDUP...)
    if method == "back-calculation"
        pull = scalar(c, "Kb")
        pull == 0 && return "none"
        pull > 0 || throw(ArgumentError("its back-calculation gain is negative"))
        if sampled
            period = evaluate_setting(c, settings[:period])
            pull * period <= 1 || throw(ArgumentError("its back-calculation gain is more than 1 / sample time"))
        end
        settings[:tracking] = setting(c, "Kb")
    end
    return method
end
# The value of a setting as it is written in a model file.
evaluate_setting(c, value) = value isa Real ? value : evaluate(c, only(values(value)))

const PID_DEFAULTS = Dict("Controller" => "PID", "Form" => "Parallel", "TimeDomain" => "Continuous-time",
    "SampleTime" => "-1", "IntegratorMethod" => "Forward Euler", "FilterMethod" => "Forward Euler",
    "ControllerParametersSource" => "internal", "P" => "1", "I" => "1", "D" => "0", "N" => "100", "UseFilter" => "on",
    "UseExternalDerivativeSource" => "off", "InitialConditionSource" => "internal", "InitialConditionForIntegrator" => "0",
    "InitialConditionForFilter" => "0", "ExternalReset" => "none", "TrackingMode" => "off", "LimitOutput" => "off",
    "SatLimitsSource" => "internal", "UpperSaturationLimit" => "inf", "LowerSaturationLimit" => "-inf",
    "AntiWindupMode" => "none", "Kb" => "1", "LimitIntegrator" => "off")

merge!(SIMULINK_DEFAULTS, Dict(
    "simulink/Logic and Bit Operations/Compare To Constant" => Dict("relop" => "<=", "const" => "3.0"),
    "simulink/Logic and Bit Operations/Compare To Zero" => Dict("relop" => "<="),
    "simulink_extras/Flip Flops/S-R Flip-Flop" => Dict("initial_condition" => "0"),
    "dspsigops/Sample and Hold" => Dict("trig" => "Rising edge", "initCond" => "0", "latchinput" => "off"),
    "simulink/Continuous/PID Controller" => PID_DEFAULTS,
    # Saved by newer versions, for both.
    "slpidlib/PID Controller" => PID_DEFAULTS,
    "simulink/Discrete/Discrete PID Controller" => merge(PID_DEFAULTS, Dict("TimeDomain" => "Discrete-time"))))

const PID_LIBRARY = ("simulink/Continuous/PID Controller", "simulink/Discrete/Discrete PID Controller", "slpidlib/PID Controller")
const TRIGGERED_LIBRARY = ("dspsigops/Sample and Hold",)

merge!(SIMULINK_BLOCKS, Dict{String, Any}(
    "simulink/Logic and Bit Operations/Compare To Constant" => c -> convert_comparison_to(c, "const"),
    "simulink/Logic and Bit Operations/Compare To Zero" => c -> convert_comparison_to(c, nothing),
    "simulink_extras/Flip Flops/S-R Flip-Flop" => convert_flip_flop,
    "simulink_extras/Flip Flops/D Flip-Flop" => c -> entry("DFlipFlop"),
    "dspsigops/Sample and Hold" => convert_sample_and_hold,
    "simulink/Continuous/PID Controller" => convert_pid,
    "slpidlib/PID Controller" => convert_pid,
    "simulink/Discrete/Discrete PID Controller" => convert_pid))
