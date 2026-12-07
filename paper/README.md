# Project paper

The editable LaTeX manuscript and recorded figures accompany the robot
implementation. [Read the compiled paper](project-paper.pdf) or visit the
[project website](https://myassinh.github.io/robotic-pollination/).

From this directory, run `make setup` once to install the local Tectonic
compiler, then `make view` to compile and open `build/main.pdf`. An existing
Tectonic or TeX Live + latexmk installation also works. Run `make check` to
check compilation, references, citations and overfull boxes.

Edit `main.tex`, `control.tex`, `evaluation.tex` and `references.bib`.
Figures 8–11 are the supplied Assisted/Manual position, force and alignment
records. `figures/README.txt` and `figures/figure-provenance.json` explain source
images, cropping, reference annotations and interpretation. The red position
references are an older camera estimate, rather than the same-run locked
flower estimate. The original four JPEGs are retained in `figures/source/`.

Ordinary builds use the prepared figure PDFs. Regenerating the annotated
figures additionally needs Pillow, ReportLab and Poppler (`pdftoppm`):
`python3 figures/prepare_figures.py`.

After editing, rebuild and copy `build/main.pdf` to `project-paper.pdf` when
publishing a new checked version. Compiler caches and build products are
ignored; the checked PDF is tracked explicitly.
