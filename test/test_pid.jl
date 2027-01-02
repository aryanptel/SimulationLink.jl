using Pkg
if dirname(Pkg.project().path) != @__DIR__
    Pkg.activate(@__DIR__)
end

module TestPID

using Embody, Test
using LinearAlgebra: I

function build(blocks, connections)
    model = Model("test")
    foreach(block -> add!(model, block...), blocks)
    foreach(connection -> connect!(model, connection), connections)
    return model
end

const METHODS = ("back-calculation", "clamping", "none")

@testset "continuous" begin
    pid = PID(2, 3, 0.5; filter = 20)
    @test check_block(pid)
    result = simulate(build(["e" => Constant(1), "c" => pid], ["e.out" => "c.in"]); stop = 2)
    @test result["c.out"] ≈ (@. 2 + 3 * result.time + 0.5 * 20 * exp(-20 * result.time)) atol = 1e-5
    result = simulate(build(["e" => Clock(), "c" => pid], ["e.out" => "c.in"]); stop = 2)
    @test result["c.out"] ≈
          (@. 2 * result.time + 1.5 * result.time^2 + 0.5 * (1 - exp(-20 * result.time))) atol = 1e-5

    # Parts that are not used have no state, and only P and D act at once.
    states(block) = length(Embody.initial_continuous(block))
    @test map(states, (PID(1), PID(1, 1), PID(1, 0, 1), PID(0, 1, 1))) == (0, 1, 1, 2)
    @test Embody.feedthrough(PID(0, 1)) == (false,) &&
          Embody.feedthrough(PID(0, 0, 1)) == (true,)
end

@testset "sampled" begin
    T, N = 0.1, 15
    errors(t) = sin(3t) + 0.4
    for method in METHODS,
        (Kp, Ki, Kd) in ((2, 3, 0.5), (2, 3, 0), (0, 3, 0.5), (2, 0, 0.5)),
        filter in (N, Inf)
        pid = PID(Kp, Ki, Kd; period = T, filter, lower = -1.5,
            upper = 2, anti_windup = method, tracking = 4)
        @test check_block(pid)
        result = simulate(
            build(["e" => Sine(frequency = 3, bias = 0.4), "c" => pid], ["e.out" => "c.in"]);
            stop = 5)
        # The same controller written as differences between samples.
        integral, slope, before, expected = 0.0, 0.0, 0.0, Float64[]
        for k in 0:49
            difference = errors(k * T)
            share = 1 / (1 + (isinf(filter) ? 0 : 1 / (filter * T)))
            slope = (1 - share) * slope + share * (difference - before) / T
            wanted = Kp * difference + integral + Kd * slope
            out = clamp(wanted, -1.5, 2)
            push!(expected, out)
            pushing = (wanted > 2 && difference > 0) || (wanted < -1.5 && difference < 0)
            integral += T * (method == "clamping" && pushing ? 0 : Ki * difference) +
                        (method == "back-calculation" ? 4T * (out - wanted) : 0)
            before = difference
        end
        @test [result["c.out"][findlast(<=(k * T + 1e-9), result.time)] for k in 0:49] ≈
              expected atol = 1e-9
    end
end

@testset "limits" begin
    # The error is 1, then -1 from t = 3. The output reaches its limit of 2 at t = 1.
    integral = Dict("none" => 3.0, "clamping" => 1.0, "back-calculation" => 2 - exp(-2))
    for method in METHODS, solver in ("variable", "stiff")

        model = build(
            ["e" => Step(time = 3, before = 1, after = -1),
                "c" => PID(1, 1; upper = 2, anti_windup = method)],
            ["e.out" => "c.in"])
        result = simulate(model; stop = 5, method = solver)
        early, late = result.time .< 3, result.time .> 3
        @test result["c.out"][early] ≈ min.(1 .+ result.time[early], 2) atol = 1e-6
        @test result["c.out"][late] ≈ (integral[method] - 1) .- (result.time[late] .- 3) atol = 1e-5
        @test any(t -> isapprox(t, 1; atol = 1e-6), result.time)       # a step ends at the limit
    end

    # The integral must not switch on and off without end at the limit.
    model = build(
        ["e" => Clock(), "neg" => Formula("1 - 0.5*t"; inputs = "t"),
            "c" => PID(4, 4; upper = 1.5, anti_windup = "clamping")],
        ["e.out" => "neg.t", "neg.out" => "c.in"])
    @test length(simulate(model; stop = 5).time) < 500

    # Exact. The output comes back to the limit of 3 at t = 0.5. From then on, the integral can make up for the falling
    # error, which holds the output there, until t = 1, where 4 * 0.5 = 4 * (1 - 0.5t).
    model = build(
        ["e" => Clock(), "neg" => Formula("1 - 0.5*t"; inputs = "t"),
            "c" => PID(4, 4; upper = 3, anti_windup = "clamping")],
        ["e.out" => "neg.t", "neg.out" => "c.in"])
    result = simulate(model; stop = 5)
    @test result["c.out"] ≈ [t <= 1 ? 3 : 3 - (t - 1)^2 for t in result.time] atol = 1e-6
    @test length(result.time) < 100

    # In a loop whose actuator is limited, anti-windup reduces the overshoot.
    function overshoot(method; period = 0)
        model = build(
            ["r" => Constant(1), "e" => Sum("+-"),
                "c" => PID(4, 4; lower = -1.5, upper = 1.5, anti_windup = method, period),
                "p" => TransferFunction([1], [2, 1])],
            ["r.out" => "e.in1", "p.out" => "e.in2", "e.out" => "c.in", "c.out" => "p.in"])
        result = simulate(model; stop = 40)
        @test result["p.out"][end] ≈ 1 atol = 1e-4
        @test all(u -> -1.5 <= u <= 1.5, result["c.out"])
        return maximum(result["p.out"]) - 1
    end
    for period in (0, 0.05)
        @test overshoot("back-calculation"; period) < overshoot("none"; period) / 2
        @test overshoot("clamping"; period) < overshoot("none"; period) / 2
    end
end

@testset "back-calculation without an integral gain" begin
    # Only a tracking gain that was given keeps an integral, and only if there is a limit.
    states(; settings...) = length(Embody.initial_continuous(PID(2; settings...)))
    @test states(upper = 1, tracking = 4) == states(lower = -1, tracking = 4) == 1
    @test states(tracking = 4) == states(upper = 1) == 0
    @test all(method -> states(; upper = 1, tracking = 4, anti_windup = method) == 0, ("clamping", "none"))

    # At the limit the integral goes to -1, which cancels the excess. It stays there until the reset at t = 4.
    for solver in ("variable", "stiff")
        pid = PID(2; upper = 1, tracking = 4, reset = "falling")
        @test check_block(pid)
        model = build(
            ["e" => Step(time = 3, before = 1, after = 0.25), "r" => Step(time = 4, before = 1, after = 0), "c" => pid],
            ["e.out" => "c.in", "r.out" => "c.reset"])
        result = simulate(model; stop = 5, method = solver)
        value(from, to) = result["c.out"][from .< result.time .< to]
        @test all(==(1), value(0, 3))
        @test all(out -> isapprox(out, -0.5; atol = 1e-4), value(3, 4))
        @test all(out -> isapprox(out, 0.5; atol = 1e-9), value(4, 5))
    end

    # The integral does not move within the limits, which must not disturb trim and linearise.
    # At the upper limit of 1 the steady integral is -3, as the error is 2.
    for period in (0, 0.1), (upper, steady, integral) in ((10, 2, 0), (1, 1, -3))
        loop = build(
            ["r" => Constant(3), "e" => Sum("+-"), "c" => PID(2; upper, tracking = 4, period),
                "p" => TransferFunction([1], [1, 1])],
            ["r.out" => "e.in1", "p.out" => "e.in2", "e.out" => "c.in", "c.out" => "p.in"])
        for point in (findop(loop, operspec(loop)), trim(loop))
            @test point.converged && point["p.out"] ≈ steady
            @test only(point.states["c"][period == 0 ? 1 : 2]) ≈ integral atol = 1e-6
        end
    end
    open_loop = build(["u" => Inport(), "c" => PID(2; upper = 10, tracking = 4), "y" => Outport()], ["u.out" => "c.in", "c.out" => "y.in"])
    system = linearise(open_loop)
    @test only(system.C * ((1im * I - system.A) \ system.B) + system.D) ≈ 2
end

@testset "trim and linearise" begin
    model = build(["u" => Inport(), "c" => PID(2, 3, 0.5; filter = 20), "y" => Outport()],
        ["u.out" => "c.in", "c.out" => "y.in"])
    system = linearise(model)
    for s in (0.3im, 4im, 50im)
        @test only(system.C * ((s * I - system.A) \ system.B) + system.D) ≈
              2 + 3 / s + 0.5 * 20s / (s + 20) rtol = 1e-6
    end

    for period in (0, 0.1)
        loop = build(
            ["r" => Constant(3), "e" => Sum("+-"), "c" => PID(2, 1, 0.1; period),
                "p" => TransferFunction([2], [1, 1])],
            ["r.out" => "e.in1", "p.out" => "e.in2", "e.out" => "c.in", "c.out" => "p.in"])
        point = findop(loop, operspec(loop))
        @test point.converged && point["p.out"] ≈ 3 && point["c.out"] ≈ 1.5
        result = simulate(loop; stop = 3, from = point)
        @test all(≈(3), result["p.out"])
    end
end

@testset "vectors" begin
    for period in (0, 0.1)
        model = build(
            ["e" => Constant([1.0, -2.0]),
                "c" => PID(1, 2, 0.1; size = (2,), upper = 3, period),
                "one" => Constant(-2), "c1" => PID(1, 2, 0.1; upper = 3, period)],
            ["e.out" => "c.in", "one.out" => "c1.in"])
        result = simulate(model; stop = 2)
        @test result["c.out"][end, :] ≈ [3, result["c1.out"][end]]
        @test check_block(PID(1, 2, 0.1; size = (2, 2), upper = 3, period))
    end
end

@testset "reset and starting values" begin
    # The integral starts at x0, and the filter state at filter_x0.
    pid = PID(2, 3, 0.5; filter = 20, x0 = 0.7, filter_x0 = -0.2)
    @test check_block(pid)
    result = simulate(build(["e" => Constant(1), "c" => pid], ["e.out" => "c.in"]); stop = 2)
    @test result["c.out"] ≈ (@. 2.7 + 3 * result.time + 20 * 0.7 * exp(-20 * result.time)) atol = 1e-5

    # The same from inputs. Those count only at the start and at a reset. The reset signal rises at 1 and falls at 2.
    function run(reset, start_inputs; period = 0, options...)
        blocks = ["e" => Constant(1), "t" => Clock(), "on" => Step(time = 1), "off" => Step(time = 2), "r" => Sum("+-"),
            "c" => PID(0, 3, 0; reset, start_inputs, period, x0 = 0.5)]
        wires = ["e.out" => "c.in", "on.out" => "r.in1", "off.out" => "r.in2"]
        reset == "none" || push!(wires, "r.out" => "c.reset")
        start_inputs == "none" || push!(wires, "t.out" => "c.x0")
        return simulate(build(blocks, wires); stop = 3, options...)
    end
    for period in (0, 0.1), (reset, last_reset) in ("none" => 0, "rising" => 1, "falling" => 2, "either" => 2)
        ends(start_inputs) = run(reset, start_inputs; period)["c.out"][end]
        @test ends("none") ≈ 0.5 + 3 * (3 - last_reset) atol = 1e-6
        @test ends("integral") ≈ last_reset + 3 * (3 - last_reset) atol = 1e-6
    end
    # A sampled block already gives the starting value in the sample of the reset.
    result = run("rising", "integral"; period = 0.1)
    @test result["c.out"][findlast(<=(1 + 1e-9), result.time)] ≈ 1

    # Both inputs, for a vector, and the filter alone.
    for period in (0, 0.1)
        inputs = ["e" => Constant([1.0, 2.0]), "i" => Constant([3.0, 4.0]), "f" => Constant([0.1, 0.2])]
        both = PID(1, 2, 0.5; start_inputs = "both", size = (2,), period, filter = 10)
        @test check_block(both)
        result = simulate(build([inputs; "c" => both], ["e.out" => "c.in", "i.out" => "c.x0", "f.out" => "c.filter_x0"]); stop = 1)
        gain = period == 0 ? 10 : 5
        @test result["c.out"][1, :] ≈ [1 + 3 + gain * 0.4, 2 + 4 + gain * 0.8]
        filter = PID(1, 0, 0.5; start_inputs = "filter", size = (2,), period, filter = 10)
        result = simulate(build([inputs; "c" => filter], ["e.out" => "c.in", "f.out" => "c.filter_x0"]); stop = 1)
        @test result["c.out"][1, :] ≈ [1 + gain * 0.4, 2 + gain * 0.8]
    end

    # A run that goes on from an earlier one keeps its states, whatever the inputs say.
    for period in (0, 0.1), start_inputs in ("none", "integral")
        blocks = ["e" => Constant(1), "t" => Constant(9), "r" => Constant(1),
            "c" => PID(0, 3, 0; reset = "rising", start_inputs, period, x0 = 0.5)]
        wires = ["e.out" => "c.in", "r.out" => "c.reset"]
        start_inputs == "none" || push!(wires, "t.out" => "c.x0")
        model = build(blocks, wires)
        first_run = simulate(model; stop = 1)
        second = simulate(model; stop = 2, from = first_run)
        @test second["c.out"][1] ≈ first_run["c.out"][end] atol = 1e-6
    end
    @test check_block(PID(1, 2, 0.1; reset = "rising", start_inputs = "both"))
    @test check_block(PID(1, 2, 0.1; reset = "either", start_inputs = "both", period = 0.1, size = (3,)))
end

@testset "mistakes" begin
    @test_throws "starting values" PID(1; x0 = Inf)
    @test_throws "`start_inputs`" PID(1; start_inputs = "all")
    @test_throws "`reset`" PID(1; reset = "level")
    @test_throws "gains must be finite" PID(Inf)
    @test_throws "filter must be positive" PID(1; filter = 0)
    @test_throws "unless the block is sampled" PID(1, 0, 1; filter = Inf)
    @test_throws "lower limit" PID(1; lower = 2, upper = 1)
    @test_throws "unknown anti-windup" PID(1; anti_windup = "magic")
    @test_throws "`tracking` must be" PID(1; tracking = -1)
    @test_throws "period" PID(1; period = -1)
end


# The output of a continuous block with clamping, with steps so short that the integral can stop and go on without end.
function clamped_by_steps(error, Kp, Ki, lower, upper, stop; step = 1e-5)
    integral, outputs = 0.0, Float64[]
    for t in 0:step:stop
        wanted = Kp * error(t) + integral
        push!(outputs, clamp(wanted, lower, upper))
        rate = Ki * error(t + step / 2)
        (wanted > upper && rate > 0 || wanted < lower && rate < 0) || (integral += step * rate)
    end
    return outputs
end

@testset "clamping stops the integral at once" begin
    clamping(Kp, Ki; options...) = PID(Kp, Ki; anti_windup = "clamping", options...)
    cases = [("2 * sin(3 * t) + 0.3", t -> 2sin(3t) + 0.3, 1, 2, -1, 1.5),       # from the issue
        ("1 + 0.6 * sin(5 * t) + 0.5 * sin(1.3 * t)", t -> 1 + 0.6sin(5t) + 0.5sin(1.3t), 2, 3, -1, 2.5),
        ("-1 - 0.8 * cos(4 * t)", t -> -1 - 0.8cos(4t), 1, 5, -1.2, Inf),
        ("cos(2 * t) + 0.2 * sin(17 * t)", t -> cos(2t) + 0.2sin(17t), 3, 20, -2, 2),
        ("cos(3 * t)", t -> cos(3t), -2, -4, -1, 1.5),                           # gains below 0
        ("sin(2 * t)", t -> sin(2t), 0, 3, -0.5, 0.7),                           # only an integral
        # While the integral stands still, steps are long. In one of them, the output leaves the limit and comes back.
        ("0.475 + 2.098 * sin(1.755 * t + 5.262) - 0.146 * sin(4.576 * t + 0.78) + 1.831 * sin(14.184 * t + 4.509)",
            t -> 0.475 + 2.098sin(1.755t + 5.262) - 0.146sin(4.576t + 0.78) + 1.831sin(14.184t + 4.509),
            0, 14.41, -1.596, 0.1442),
        ("-0.43 + 1.59 * sin(1.77 * t + 4.6) + 1.01 * sin(5.43 * t + 3.98) - 1.93 * sin(16.01 * t + 5.56)",
            t -> -0.43 + 1.59sin(1.77t + 4.6) + 1.01sin(5.43t + 3.98) - 1.93sin(16.01t + 5.56), 1.92, 5.12, -1.28, 1.8)]
    for (formula, error, Kp, Ki, lower, upper) in cases, method in ("variable", "stiff")
        model = build(["t" => Clock(), "e" => Formula(formula; inputs = "t"),
                "c" => clamping(Kp, Ki; lower, upper)], ["t.out" => "e.t", "e.out" => "c.in"])
        result = simulate(model; stop = 5, method, reltol = 1e-7, abstol = 1e-8)
        # Its own error is up to 4e-4, and 4e-5 with steps of 1e-6.
        expected = clamped_by_steps(error, Kp, Ki, lower, upper, 5)
        found = [expected[round(Int, t / 1e-5) + 1] for t in result.time]
        @test result["c.out"] ≈ found atol = 5e-4 norm = x -> maximum(abs, x)
        @test length(result.time) < 700
    end

    # Each element of a vector on its own, and after a reset while one is at its limit.
    model = build(["t" => Clock(), "e1" => Formula("2 * sin(3 * t)"; inputs = "t"),
            "e2" => Formula("cos(2 * t)"; inputs = "t"), "e" => Mux(2),
            "again" => Step(time = 2.2, before = 0, after = 1),
            "c" => clamping(1, 2; lower = -1, upper = 1.5, size = (2,), reset = "rising")],
        ["t.out" => "e1.t", "t.out" => "e2.t", "e1.out" => "e.in1", "e2.out" => "e.in2", "e.out" => "c.in",
            "again.out" => "c.reset"])
    result = simulate(model; stop = 5)
    for (k, error) in enumerate((t -> 2sin(3t), t -> cos(2t)))
        before = clamped_by_steps(error, 1, 2, -1, 1.5, 2.2)
        after = clamped_by_steps(t -> error(t + 2.2), 1, 2, -1, 1.5, 2.8)
        late = result.time .> 2.2
        @test all(abs(y - before[round(Int, t / 1e-5) + 1]) < 3e-4
        for (t, y) in zip(result.time[.!late][1:(end - 1)], result["c.out"][.!late, k]))
        @test all(abs(y - after[round(Int, (t - 2.2) / 1e-5) + 1]) < 3e-4
        for (t, y) in zip(result.time[late], result["c.out"][late, k]))
    end
end

@testset "clamping in a loop, and going on in the middle" begin
    function loop()
        build(["r" => Sine(amplitude = 3, frequency = 1.3), "e" => Sum("+-"),
                "c" => PID(2, 6, 0.1; filter = 30, lower = -1, upper = 1.2, anti_windup = "clamping"),
                "plant" => TransferFunction([2], [0.5, 1])],
            ["r.out" => "e.in1", "plant.out" => "e.in2", "e.out" => "c.in", "c.out" => "plant.in"])
    end
    precise = (reltol = 1e-9, abstol = 1e-10)
    whole = simulate(loop(); stop = 10, precise...)["plant.out"][end]
    @test simulate(loop(); stop = 10)["plant.out"][end] ≈ whole atol = 1e-4
    @test simulate(loop(); stop = 10, method = "stiff", precise...)["plant.out"][end] ≈ whole atol = 1e-7
    @test simulate(loop(); stop = 10, step = 0.001)["plant.out"][end] ≈ whole atol = 1e-2
    for t in (1.0, 1.7, 3.4)
        half = final_state(simulate(loop(); stop = t, precise...))
        @test simulate(loop(); from = half, stop = 10, precise...)["plant.out"][end] ≈ whole atol = 1e-7
        point = operating_point(loop(); time = t, precise...)
        @test simulate(loop(); from = point, start = t, stop = 10, precise...)["plant.out"][end] ≈ whole atol = 1e-7
    end

    # After a jump of the error, the output changes at the same moment.
    model = build(["e" => Step(time = 3, before = 1, after = -1),
            "c" => PID(1, 1; upper = 2, anti_windup = "clamping")], ["e.out" => "c.in"])
    result = simulate(model; stop = 5)
    @test result["c.out"][result.time .== 3] ≈ [2, 0] atol = 1e-9
end

end
