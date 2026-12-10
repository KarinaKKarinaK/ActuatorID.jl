module ActuatorIDMakieExt

using ActuatorID
using Makie
using Printf

# slider range of each parameter around its fitted value
function slider_values(name, value)
    name in (:gravity_sin, :gravity_cos) && return range(-max(2 * abs(value), 5.0), max(2 * abs(value), 5.0); length = 401)
    floor = name === :delay ? 0.05 : name in (:deadband, :backlash) ? 0.01 : name === :load_friction ? 0.3 : 1.0
    return range(0.0, max(3 * value, floor); length = 401)
end

function ActuatorID.explore_live(log, result::FitResult; title = "Joint explorer",
        names = (:k, :kv, :b, :c, :limit, :delay, :gravity_sin, :gravity_cos, :deadband, :backlash, :load_friction))
    fitted = result.params
    info = Dict(name => (unit, meaning) for (name, unit, meaning) in ActuatorID.PARAMETER_INFO)
    figure = Figure(; size = (1500, 900))

    axis = Axis(figure[1, 1]; title, ylabel = "joint angle, rad")
    lines!(axis, log.t, log.command; color = :gray60, label = "command sent to the motor")
    lines!(axis, log.t, log.angle; color = :dodgerblue, linewidth = 2, label = "measured by the encoder")
    hidexdecorations!(axis; grid = false)

    # one slider per parameter, labelled with what it means, its unit and what the fit found
    start(name) = (value = getfield(fitted, name); isfinite(value) ? value : 1e4)
    function describe(name)
        unit, meaning = info[name]
        return isempty(unit) ? "$name: $meaning" : "$name: $meaning [$unit]"
    end
    function fitted_note(name)
        name in result.free || return "not fitted"
        error = getfield(result.stderr, name)
        return isfinite(error) ? @sprintf("fit %.4g ± %.2g", getfield(fitted, name), error) :
               @sprintf("fit %.4g, not pinned down", getfield(fitted, name))
    end
    panel = figure[1:2, 2] = GridLayout()
    Label(panel[1, 1:2], "Drag a slider to change a parameter.\nValues are relative to the inertia the joint moves.";
        halign = :left, justification = :left, color = :gray30)
    sliders = map(enumerate(names)) do (i, name)
        Label(panel[2i, 1:2], describe(name); halign = :left, fontsize = 14)
        slider = Slider(panel[2i+1, 1]; range = slider_values(name, start(name)), startvalue = start(name), width = 330)
        Label(panel[2i+1, 2], lift(x -> @sprintf("%.4g   (%s)", x, fitted_note(name)), slider.value);
            halign = :left, fontsize = 13, color = :gray25, width = 230)
        slider
    end
    rowgap!(panel, 4)

    # every slider move re-runs the real model, so backlash and the motion profile are included
    model = lift((slider.value for slider in sliders)...) do values...
        changed = map(fieldnames(ServoParams)) do field
            i = findfirst(==(field), names)
            i === nothing ? getfield(fitted, field) : values[i]
        end
        angle = simulate(ServoParams(changed...), log.t, log.command; angle0 = log.angle[1], tol = 1e-6)
        angle === nothing ? fill(NaN, length(log.t)) : angle
    end
    lines!(axis, log.t, model; color = :crimson, linewidth = 2, label = "model with the slider values")
    axislegend(axis; position = :rb)

    # what the model does not explain, in thousandths of a radian
    miss = Axis(figure[2, 1]; xlabel = "time, s", ylabel = "model minus measured, mrad")
    lines!(miss, log.t, lift(m -> 1000 .* (m .- log.angle), model); color = :crimson)
    hlines!(miss, [0.0]; color = :gray60)
    linkxaxes!(axis, miss)
    on(model) do _
        autolimits!(miss)
    end

    rms = lift(m -> @sprintf("Error now: %.2f mrad RMS.   With the fitted values: %.2f mrad.",
            1000 * sqrt(sum(abs2, m .- log.angle) / length(m)), 1000 * result.rmse), model)
    Label(figure[3, 1], rms; fontsize = 20, halign = :left)
    button = Button(figure[3, 2]; label = "Back to the fitted values")
    on(button.clicks) do _
        for (slider, name) in zip(sliders, names)
            set_close_to!(slider, start(name))
        end
    end
    colsize!(figure.layout, 1, Relative(0.6))
    rowsize!(figure.layout, 2, Relative(0.24))
    return figure
end

end
