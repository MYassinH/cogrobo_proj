COGNITIVE ROBOTICS PAPER

Run from this paper/ directory (make setup once on a new machine):
  make view    Build and open build/main.pdf
  make pdf     Build without opening (also the default make target)
  make watch   Rebuild when manuscript, bibliography or figure files change
  make check   Build and check references, citations and layout warnings
  make clean   Remove build output while retaining sources and compiler

EDITABLE SOURCES
  main.tex          Title, abstract, introduction, setup, perception, conclusion
  control.tex       Current approach, hemisphere control and haptic equations
  evaluation.tex    Recorded control examples and interpretation
  references.bib    Editable bibliography
  figures/README.txt  Provenance and preparation of Figures 8--11

Figure 8 is the recorded Assisted XYZ approach; Figure 9 is Manual XYZ.
Both show red references from an older camera-estimated flower centre.
Assisted retains black automatic-approach references. Figure 10 is Touch X
commanded force after handover; Figure 11 is normal alignment in the same
Assisted run as Figure 8. All four plots are now included in the PDF.
Figures 1--7 are retained. Old figures remain available but unused source
files do not appear in the revised PDF.

The paper incorporates the haptic ZIP supplied on 7 December 2026 and was
checked against local repository commit 8e3d690. See REVISION-NOTES.txt for
source mapping and interpretation details. Original ZIPs in Downloads are
unchanged. No simulator, robot controller or device code was modified.

The build setup is copied from ~/prog_rep. The local Tectonic compiler and
cached packages are in .tools/; no system LaTeX installation is needed.
Additional packages are downloaded on first use. make setup reinstalls
the pinned compiler with checksum verification if its executable is removed.
LaTeX/BibTeX reruns, logs and SyncTeX files are handled in build/.
VS Code LaTeX Workshop uses the same helper and build/main.pdf.
