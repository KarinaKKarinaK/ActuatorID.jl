# Levenberg-Marquardt for least squares, with the exact Jacobian from ForwardDiff.
# Fitting a simulation to a measurement is a sum of squared residuals, and this method
# uses that structure: it needs far fewer simulations than a general optimizer.

# simulations used by the last search, for benchmarks
const COUNT = Ref(0)

"""
    levenberg_marquardt(residual, x0; iterations = 100, tolerance = 1e-9)

Minimise `sum(abs2, residual(x))` starting from `x0`. Returns the best `x`, its
cost and whether the search converged: either the cost stopped improving by more
than `tolerance` (relative), or no downhill step exists at working precision.
"""
function levenberg_marquardt(residual, x0; iterations = 100, tolerance = 1e-9, max_step = 1.0,
        chunk = min(length(x0), 12))
    x = float.(collect(x0))
    r = residual(x)
    cost = sum(abs2, r)
    damping = 1e-3
    config = ForwardDiff.JacobianConfig(residual, x, ForwardDiff.Chunk(chunk))
    converged = false
    evaluations = 1
    for _ in 1:iterations
        jacobian = ForwardDiff.jacobian(residual, x, config)
        evaluations += 1
        all(isfinite, jacobian) || break
        curvature = jacobian' * jacobian
        slope = jacobian' * r
        improved = false
        while damping < 1e12
            # values far from any sensible servo can overflow the curvature; more
            # damping then gives a smaller, usable step, where a solve would throw
            system = curvature + damping * Diagonal(diag(curvature) .+ 1e-12)
            step = try
                all(isfinite, system) ? -(system \ slope) : nothing
            catch problem
                problem isa Union{SingularException, LAPACKException, ArgumentError} || rethrow()
                nothing
            end
            if step === nothing || !all(isfinite, step)
                damping *= 10
                continue
            end
            # no value may change by more than `max_step` at once; the values are logs,
            # so this keeps one bad step from sending a parameter to zero or infinity
            step .= clamp.(step, -max_step, max_step)
            # a step this small cannot change the result: the search has arrived
            if maximum(abs, step) < 1e-7
                converged = true
                break
            end
            trial = x .+ step
            trial_r = residual(trial)
            evaluations += 1
            trial_cost = sum(abs2, trial_r)
            if isfinite(trial_cost) && trial_cost < cost
                small = cost - trial_cost <= tolerance * cost
                x, r, cost = trial, trial_r, trial_cost
                damping = max(damping / 3, 1e-9)
                improved = true
                small && (converged = true)
                break
            end
            damping *= 4
        end
        # no downhill step at any damping also means there is nowhere left to go
        (converged || !improved) && (converged = true; break)
    end
    COUNT[] = evaluations
    return x, cost, converged
end
