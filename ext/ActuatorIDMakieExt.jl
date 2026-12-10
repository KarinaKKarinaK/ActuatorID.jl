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
    figure = Figure(; size = (1250, 720))
    axis = Axis(figure[1, 1]; title, xlabel = "time, s", ylabel = "angle, rad")
    lines!(axis, log.t, log.command; color = :gray60, label = "command")
    lines!(axis, log.t, log.angle; color = :dodgerblue, linewidth = 2, label = "measured")

    start(name) = (value = getfield(fitted, name); isfinite(value) ? value : 1e4)
    grid = SliderGrid(figure[1, 2],
        ((label = String(name), range = slider_values(name, start(name)), startvalue = start(name),
            format = x -> @sprintf("%.4g", x)) for name in names)...; width = 330, tellheight = false)

    # every slider move re-runs the real model, so backlash and the motion profile are included
    model = lift((slider.value for slider in grid.sliders)...) do values...
        changed = map(fieldnames(ServoParams)) do field
            i = findfirst(==(field), names)
            i === nothing ? getfield(fitted, field) : values[i]
        end
        angle = simulate(ServoParams(changed...), log.t, log.command; angle0 = log.angle[1], tol = 1e-6)
        angle === nothing ? fill(NaN, length(log.t)) : angle
    end
    lines!(axis, log.t, model; color = :crimson, linewidth = 2, label = "model")
    axislegend(axis; position = :rb)

    rms = lift(m -> @sprintf("%.2f mrad RMS error (fitted values: %.2f)",
            1000 * sqrt(sum(abs2, m .- log.angle) / length(m)), 1000 * result.rmse), model)
    Label(figure[2, 1], rms; fontsize = 20, halign = :left)
    button = Button(figure[2, 2]; label = "Back to the fitted values")
    on(button.clicks) do _
        for (slider, name) in zip(grid.sliders, names)
            set_close_to!(slider, start(name))
        end
    end
    colsize!(figure.layout, 1, Relative(0.66))
    return figure
end

end
