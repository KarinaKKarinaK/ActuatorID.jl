"""
    load_log(path)

Read a CSV log of one joint. The first line names the columns; `t` (seconds),
`command` and `angle` (radians) are required and any other column is ignored.

# Examples

```julia
using ActuatorID
log = load_log("joint.csv")   # (t = [...], command = [...], angle = [...])
length(log.t)                 # one entry per row of the file
```
"""
function load_log(path)
    lines = filter(!isempty, strip.(readlines(path)))
    length(lines) >= 2 || throw(ArgumentError("$path has no data rows"))
    header = strip.(split(lines[1], ','))
    function column(name)
        i = findfirst(==(name), header)
        i === nothing && throw(ArgumentError("$path has no column named $name"))
        return [parse(Float64, split(line, ',')[i]) for line in lines[2:end]]
    end
    return (; t = column("t"), command = column("command"), angle = column("angle"))
end

"""
    save_log(path, log)

Write a log with fields `t`, `command` and `angle` as CSV, the format `load_log` reads.

# Examples

```julia
using ActuatorID, Random
p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))
result = fit(log.t, log.command, log.angle)
save_log("joint.csv", log)    # first line: t,command,angle
load_log("joint.csv").t == log.t   # true
```
"""
function save_log(path, log)
    open(path, "w") do io
        println(io, "t,command,angle")
        for i in eachindex(log.t)
            println(io, log.t[i], ',', log.command[i], ',', log.angle[i])
        end
    end
    return path
end
