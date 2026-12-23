# Build the documentation site:
#   julia --project=docs -e 'using Pkg; Pkg.develop(path = "."); Pkg.instantiate()'
#   python3 docs/make_python_api.py
#   julia --project=docs docs/make.jl
using Documenter
using ActuatorID

DocMeta.setdocmeta!(ActuatorID, :DocTestSetup, :(using ActuatorID); recursive = true)

makedocs(;
    sitename = "ActuatorID.jl",
    modules = [ActuatorID],
    checkdocs = :exports,
    authors = "Karina Barbara Kalicka-Molin",
    repo = Remotes.GitHub("KarinaKKarinaK", "ActuatorID.jl"),
    format = Documenter.HTML(; prettyurls = get(ENV, "CI", nothing) == "true", edit_link = "main"),
    pages = ["Home" => "index.md", "Julia API" => "api.md", "Python API" => "python.md"],
)

deploydocs(; repo = "github.com/KarinaKKarinaK/ActuatorID.jl.git", devbranch = "main")
