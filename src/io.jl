"""
    load_log(path)

Read a CSV log of one joint. The first line names the columns; `t` (seconds),
`command` and `angle` (radians) are required and any other column is ignored.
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
