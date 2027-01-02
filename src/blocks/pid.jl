const ANTI_WINDUP = ["back-calculation", "clamping", "none"]
const START_INPUTS = ["none", "integral", "filter", "both"]

"""
    PID(Kp, Ki = 0, Kd = 0; period = 0, filter = 100, lower = -Inf, upper = Inf,
        anti_windup = "back-calculation", tracking = 0, reset = "none", x0 = 0, filter_x0 = 0,
        start_inputs = "none", size = ())

A controller that acts on an error: `Kp + Ki / s + Kd * filter * s / (s + filter)`. With a
`period` in seconds it is sampled; otherwise it is continuous.

- `filter` smooths the derivative, in radians per second. Higher is closer to a true
  derivative, and passes more noise. A sampled block accepts `Inf`.
- `lower` and `upper` limit the output.
- `anti_windup` stops the integral from growing while the output is at a limit.
  `"back-calculation"` pulls it back by `tracking` times what the limit cuts off, and
  `"clamping"` holds it while the error would push further. A `tracking` of 0 chooses
  a value: `Ki / Kp`, or else `sqrt(Ki / Kd)`, or else `filter`.
- `x0` and `filter_x0` are the starting values of the integral, already multiplied by `Ki`, and of the
  derivative filter. A new controller can so take over from another one without a jump.
- `start_inputs` adds inputs that give them instead: `"integral"` the input `x0`, `"filter"` the input
  `filter_x0`, and `"both"` both. They count at the start of the run and at each reset.
- `reset` adds an input that sets both back to their starting values: when it `"rising"` becomes positive,
  `"falling"` stops being positive, or `"either"`.

The sampled form adds to its integral after each sample (forward Euler), so the output uses the
errors up to the sample before. The derivative uses the present error (backward Euler).

A part whose gain is 0 has no state, unless it has a starting value. With an output limit, `"back-calculation"` and a `tracking`
above 0, there is an integral even if `Ki` is 0: the limit still changes it, as in Simulink®. The states are the integral,
already multiplied by `Ki`, and then that of the derivative filter.

Ports: input `in`, the error, and output `out`, both of the given `size`. If used, also the scalar input
`reset`, and the inputs `x0` and `filter_x0` of the given `size`.
"""
struct PID{R <: SampleTime, N} <: AbstractBlock
    kp::Float64
    ki::Float64
    kd::Float64
    filter::Float64
    lower::Float64
    upper::Float64
    anti_windup::String
    tracking::Float64           # as given
    pull::Float64               # what is used
    rate::R
    size::Dims{N}
    reset::Symbol
    x0::Float64
    filter_x0::Float64
    start_inputs::String

    function PID(Kp::Real, Ki::Real = 0, Kd::Real = 0; period::Real = 0,
            filter::Real = 100, lower::Real = -Inf,
            upper::Real = Inf, anti_windup::AbstractString = "back-calculation",
            tracking::Real = 0, size::Dims{N} = (), reset::Union{Symbol, AbstractString} = "none",
            x0::Real = 0, filter_x0::Real = 0, start_inputs::AbstractString = "none") where {N}
        all(isfinite, (Kp, Ki, Kd)) ||
            throw(ArgumentError("the gains must be finite, got $Kp, $Ki and $Kd"))
        rate = iszero(period) ? Continuous() : Periodic(period)
        filter > 0 && (isfinite(filter) || rate isa Periodic) || throw(ArgumentError(
            "the derivative filter must be positive, and finite unless the block is sampled; got $filter"))
        lower < upper ||
            throw(ArgumentError("the lower limit must be below the upper limit, got $lower and $upper"))
        anti_windup in ANTI_WINDUP ||
            throw(ArgumentError("unknown anti-windup `$anti_windup`; use one of $(quoted_list(ANTI_WINDUP))"))
        isfinite(tracking) && tracking >= 0 ||
            throw(ArgumentError("`tracking` must be 0 or more, got $tracking"))
        isfinite(x0) && isfinite(filter_x0) ||
            throw(ArgumentError("the starting values must be finite, got $x0 and $filter_x0"))
        start_inputs in START_INPUTS || throw(ArgumentError(
            "`start_inputs` must be one of $(quoted_list(START_INPUTS)); got `$start_inputs`"))
        pull = tracking > 0 ? tracking :
               Kp != 0 ? abs(Ki / Kp) : Kd != 0 ? sqrt(abs(Ki / Kd)) : filter
        # Pulling back by more than the whole excess in one sample would overshoot.
        rate isa Periodic && (pull = min(pull, 1 / Float64(rate.period)))
        build(rate::R, pull) where {R} = new{R, N}(
            Kp, Ki, Kd, filter, lower, upper, anti_windup, tracking, pull, rate, size,
            check_reset(reset), x0, filter_x0, start_inputs)
        return build(rate, pull)
    end
end

integral_input(block::PID) = block.start_inputs in ("integral", "both")
filter_input(block::PID) = block.start_inputs in ("filter", "both")
has_integral(block::PID) = block.ki != 0 || block.x0 != 0 || integral_input(block) || limit_moves_integral(block)
# With a tracking gain that was given, back-calculation changes the integral even if its own gain is 0.
limit_moves_integral(block::PID) = block.anti_windup == "back-calculation" && block.tracking > 0 &&
                                   (isfinite(block.lower) || isfinite(block.upper))
has_filter(block::PID) = block.kd != 0 || block.filter_x0 != 0 || filter_input(block)

function inports(block::PID)
    (Port(:in; size = block.size), reset_ports(block)...,
        (integral_input(block) ? (Port(:x0; size = block.size),) : ())...,
        (filter_input(block) ? (Port(:filter_x0; size = block.size),) : ())...)
end
outports(block::PID) = (Port(:out; size = block.size),)
# A continuous block is reset by an event. A sampled one looks at the signal itself.
function feedthrough(block::PID)
    map(inports(block)) do port
        port.name === :in ? block.kp != 0 || block.kd != 0 :
        port.name === :reset ? block.rate isa Periodic : true
    end
end
sample_time(block::PID) = block.rate

# The states are those of the integral, and then of the filter. In the discrete state follow whether the reset signal
# of a sampled block was positive (-1 if unknown), and, if inputs give the starting values, whether the states are from
# an operating point, and so stay when the block starts.
pid_count(block::PID) = (has_integral(block) + has_filter(block)) * prod(block.size)
# Without a gain, only a limit moves the integral.
idle_states(block::PID) = has_integral(block) && block.ki == 0 ? (1:prod(block.size)) : 1:0
function pid_states(block::PID)
    count = prod(block.size)
    return [fill(block.x0, has_integral(block) * count); fill(block.filter_x0, has_filter(block) * count)]
end
starts_from_input(block::PID) = block.start_inputs != "none"
start_flag(block::PID) = starts_from_input(block) ? [0.0] : Float64[]
initial_continuous(block::PID{Continuous}) = pid_states(block)
initial_discrete(block::PID{Continuous}) = [
    repeat([PID_UNDECIDED, 0.0, 0.0], clamps(block) * prod(block.size)); start_flag(block)]
initial_discrete(block::PID{Periodic}) = [pid_states(block); fill(-1.0, has_reset(block)); start_flag(block)]
main_states(::PID{Continuous}) = 0
main_states(block::PID{Periodic}) = pid_count(block)

function restore_state!(x, z, block::PID, savedX, savedZ, t)
    copyto!(x, savedX)
    copyto!(z, savedZ)
    starts_from_input(block) && (z[end] = 1)
    return nothing
end

# The starting value of state k.
function start_value(block::PID, u, k)
    count = prod(block.size)
    ofIntegral = has_integral(block) && k <= count
    element = ofIntegral ? k : k - has_integral(block) * count
    first = 2 + has_reset(block)
    ofIntegral && return integral_input(block) ? u[first][element] : block.x0
    return filter_input(block) ? u[first + integral_input(block)][element] : block.filter_x0
end
pid_restart!(states, block::PID, u) = foreach(k -> states[k] = start_value(block, u, k), 1:pid_count(block))
function start!(x, z, block::PID, u, t)
    starts_from_input(block) || return nothing
    z[end] > 0 || pid_restart!(block.rate isa Periodic ? z : x, block, u)
    z[end] = 0
    return nothing
end

# State k of a sampled block at this sample, which can be one of a reset.
function state_now(block::PID{Periodic}, z, u, k)
    has_reset(block) || return z[k]
    was, positive = z[pid_count(block) + 1], u[2][] > 0
    return was >= 0 && positive != (was > 0) && resets(block, positive) ? start_value(block, u, k) : z[k]
end
state_now(::PID{Continuous}, x, u, k) = x[k]

# How fast the filter follows, per second. For a sampled one, over a whole sample.
filter_gain(block::PID{Continuous}) = block.filter
filter_gain(block::PID{Periodic}) = 1 / (1 / block.filter + Float64(block.rate.period))

# For element k: the output before limiting, and the derivative part of it.
function pid_parts(block::PID, states, u, k)
    error = u[1][k]
    integral = has_integral(block) ? state_now(block, states, u, k) : zero(eltype(states))
    slope = has_filter(block) ?
            filter_gain(block) *
            (block.kd * error - state_now(block, states, u, has_integral(block) * prod(block.size) + k)) :
            zero(error)
    return block.kp * error + integral + slope, slope
end

function pid_outputs!(y, block, states, u)
    for k in eachindex(IndexLinear(), y)
        y[k] = clamp(first(pid_parts(block, states, u, k)), block.lower, block.upper)
    end
end
function outputs!(y, block::PID{Continuous}, x, z, u, t)
    clamps(block) || return pid_outputs!(y[1], block, x, u)
    for k in eachindex(IndexLinear(), y[1])
        mode = pid_memory(z, k)[1]
        # At a limit, this is the output until an event ends it, whatever the solver tries.
        y[1][k] = abs(mode) in (PID_BEYOND, PID_HELD) ? limit_at(block, mode) :
                  clamp(first(clamped_parts(block, x, z, u, k)), block.lower, block.upper)
    end
    return nothing
end
outputs!(y, block::PID{Periodic}, x, z, u, t) = pid_outputs!(y[1], block, z, u)

# ---- Clamping in a continuous block ----

# While the error pushes the output against a limit, and the other parts pull it back more slowly than the integral
# would push it out, the integral would stop and go on without end. What it does on average is to hold the output
# exactly at the limit. So each element is in one of these modes, positive at the upper limit and negative at the
# lower one:
#
# - PID_FREE: the integral follows the error.
# - PID_BEYOND a limit: the integral stands still, unless the error moves it back.
# - PID_HELD at a limit, as above. Then the integral is whatever keeps the output there. The state goes on as if it
#   were free, which shows when the output leaves the limit: as soon as it would fall (at the upper limit) with a free integral.
#
# Until the first step, and when a model is trimmed or linearised, the mode is PID_UNDECIDED. There, it depends
# only on the present values, and changes gradually, so that `trim` can find its way.
const PID_FREE, PID_BEYOND, PID_HELD, PID_UNDECIDED = 0.0, 1.0, 2.0, 3.0

# Memory for each element: the mode, how much larger the state is than the integral, and, while held, the sum
# of the other parts after the last step. In a step, the state grows and the offset stays.
clamps(block::PID{Continuous}) = block.anti_windup == "clamping" && block.ki != 0 &&
                                 (isfinite(block.lower) || isfinite(block.upper))
pid_memory(z, k) = view(z, (3k - 2):3k)

# The output of element k before limiting, and the part of it that is not from the integral.
function clamped_parts(block, x, z, u, k)
    offset = pid_memory(z, k)[2]
    wanted = first(pid_parts(block, x, u, k))
    return wanted - offset, wanted - x[k]
end

limit_at(block, side) = side > 0 ? block.upper : block.lower
# How far `value` is beyond a limit.
beyond_limit(block, value, side) = side * (value - limit_at(block, side))
# What can be rounding, for signals of this size.
pid_rounding(values...) = 64eps() * maximum(abs, values)

# The mode of element k that follows from the present values. It changes only at events.
function mode_now(block, x, z, u, k)
    mode, _, others_before = pid_memory(z, k)
    wanted, others = clamped_parts(block, x, z, u, k)
    side = mode == PID_UNDECIDED || mode == PID_FREE ? (wanted > block.upper) - (wanted < block.lower) : sign(mode)
    side == 0 && return PID_FREE
    limit = limit_at(block, side)
    if abs(mode) == PID_HELD
        beyond_limit(block, wanted, side) < -pid_rounding(limit, others, x[k]) && return PID_FREE
        # Back out, and the integral stops at its highest value.
        return side * (side * (others - others_before) > pid_rounding(limit, others) ? PID_BEYOND : PID_HELD)
    elseif beyond_limit(block, wanted, side) >= 0
        return side * PID_BEYOND
    end
    return side * block.ki * u[1][k] > 0 ? side * PID_HELD : PID_FREE
end

# Go on in the mode that follows from the present values, and while held, set the offset so that the output is at
# the limit.
function follow_mode!(z, block, x, u, k)
    now, mode = pid_memory(z, k), mode_now(block, x, z, u, k)
    wanted, others = clamped_parts(block, x, z, u, k)
    wasHeld = abs(now[1]) == PID_HELD
    limit = limit_at(block, mode == PID_FREE ? now[1] : mode)
    if abs(mode) == PID_HELD && !wasHeld
        # With steps of a fixed length, it can already be far inside.
        beyond_limit(block, wanted, mode) < -1e-9 * max(abs(limit), abs(others), abs(x[k])) && (mode = PID_FREE)
    end
    if abs(mode) == PID_HELD
        # Not while it is just leaving: only the values before that count.
        isLeaving = wasHeld && (beyond_limit(block, wanted, mode) < 0 || mode * (others - now[3]) > 0)
        isLeaving || (now[2] = x[k] + others - limit; now[3] = others)
    elseif abs(mode) == PID_BEYOND && wasHeld
        now[2] = x[k] + now[3] - limit
    end
    now[1] = mode
    return nothing
end
function accept!(z, block::PID{Continuous}, x, u, t)
    clamps(block) && foreach(k -> follow_mode!(z, block, x, u, k), 1:prod(block.size))
    return nothing
end

# An operating point has the integral itself as the state.
function keep_state(block::PID{Continuous}, x, z, y, u)
    clamps(block) || return copy(x), copy(z)
    x, z = copy(x), copy(z)
    for k in 1:prod(block.size)
        x[k] -= pid_memory(z, k)[2]
        pid_memory(z, k) .= (PID_UNDECIDED, 0, 0)
    end
    return x, z
end

# While held, the integral stops where the other parts turn, and leaves where the output would turn. Beyond a limit, the
# integral stands still, so the solver takes long steps. Within one of them, the output could come back from
# the limit and return to it, or the error could move the integral back for a moment. How far and how fast are then values that turn.
turn_count(block::PID{Continuous}) = clamps(block) ? 2prod(block.size) : 0
function turns_matter(block::PID{Continuous}, z)
    return any(k -> abs(pid_memory(z, k)[1]) in (PID_BEYOND, PID_HELD), 1:prod(block.size))
end
events_change_memory(block::PID{Continuous}) = clamps(block)
# At a limit, the block follows its mode, and the conditions only tell when that ends.
function conditions_switch(block::PID{Continuous}, z)
    !clamps(block) || any(k -> pid_memory(z, k)[1] in (PID_FREE, PID_UNDECIDED), 1:prod(block.size))
end
function turning_values!(values, block::PID{Continuous}, x, z, u, t)
    for k in 1:prod(block.size)
        mode = pid_memory(z, k)[1]
        wanted, others = clamped_parts(block, x, z, u, k)
        if abs(mode) == PID_HELD
            values[2k - 1], values[2k] = wanted, others
        elseif abs(mode) == PID_BEYOND
            values[2k - 1] = max(-beyond_limit(block, wanted, sign(mode)), 0.0)
            values[2k] = max(-sign(mode) * block.ki * u[1][k], 0.0)
        else
            values[2k - 1], values[2k] = 0.0, 0.0
        end
    end
    return nothing
end

function clamped_rate(block::PID{Continuous}, x, z, u, k)
    rate, mode = block.ki * u[1][k], pid_memory(z, k)[1]
    if mode == PID_UNDECIDED
        side = rate > 0 ? 1 : -1
        range = isfinite(block.upper - block.lower) ? block.upper - block.lower :
                abs(isfinite(block.upper) ? block.upper : block.lower)
        excess = beyond_limit(block, first(clamped_parts(block, x, z, u, k)), side)
        return rate * clamp(1 - excess / (0.01 * (range > 0 ? range : 1.0)), 0, 1)
    end
    # Until the event is found, the solver must see the smooth motion, whatever it tries.
    return abs(mode) == PID_BEYOND && mode * rate > 0 ? 0.0 : rate
end

function pid_rates!(stateRates, block, states, u)
    count = prod(block.size)
    for k in 1:count
        wanted, slope = pid_parts(block, states, u, k)
        if has_integral(block)
            rate = block.ki * u[1][k]
            if block.anti_windup == "back-calculation"
                rate += block.pull * (clamp(wanted, block.lower, block.upper) - wanted)
            elseif block.anti_windup == "clamping"
                (rate > 0 ? wanted > block.upper : wanted < block.lower) && (rate = 0.0)
            end
            stateRates[k] = rate
        end
        has_filter(block) && (stateRates[has_integral(block) * count + k] = slope)
    end
end
function derivatives!(dx, block::PID{Continuous}, x, z, u, t)
    pid_rates!(dx, block, x, u)
    clamps(block) && foreach(k -> dx[k] = clamped_rate(block, x, z, u, k), 1:prod(block.size))
    return nothing
end
function update!(znext, block::PID{Periodic}, x, z, u, t)
    copyto!(znext, z)
    pid_rates!(znext, block, z, u)
    T, count = Float64(block.rate.period), pid_count(block)
    for k in 1:count
        znext[k] = state_now(block, z, u, k) + T * znext[k]
    end
    has_reset(block) && (znext[count + 1] = u[2][] > 0)
    return nothing
end

# At a limit the output bends. With clamping, a third condition says whether the output is beyond it, and not held
# there. The last condition is the reset signal.
function limit_conditions(block::PID)
    block.lower == -Inf && block.upper == Inf ? 0 : (2 + clamps(block)) * prod(block.size)
end
condition_count(block::PID{Continuous}) = limit_conditions(block) + has_reset(block)
function conditions!(on, block::PID{Continuous}, x, z, u, t)
    if clamps(block)
        for k in 1:prod(block.size)
            mode = mode_now(block, x, z, u, k)
            on[3k - 2], on[3k - 1], on[3k] = mode > 0, mode < 0, abs(mode) == PID_BEYOND
        end
    else
        for k in 1:(limit_conditions(block) ÷ 2)
            wanted, _ = pid_parts(block, x, u, k)
            on[2k - 1], on[2k] = wanted > block.upper, wanted < block.lower
        end
    end
    has_reset(block) && (on[end] = u[2][] > 0)
    return nothing
end
function event!(x, block::PID{Continuous}, k::Int, on, z, u, t)
    if k <= limit_conditions(block)
        clamps(block) && follow_mode!(z, block, x, u, (k + 2) ÷ 3)
        return nothing
    end
    resets(block, on) || return nothing
    pid_restart!(x, block, u)
    clamps(block) && foreach(k -> pid_memory(z, k) .= (PID_FREE, 0, 0), 1:prod(block.size))
    return nothing
end
