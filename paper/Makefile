.DEFAULT_GOAL := pdf
.PHONY: setup pdf build view watch check clean help

PYTHON ?= python3

setup:
	$(PYTHON) scripts/report.py setup

pdf build:
	$(PYTHON) scripts/report.py build

view:
	$(PYTHON) scripts/report.py view

watch:
	$(PYTHON) scripts/report.py watch

check:
	$(PYTHON) scripts/report.py check

clean:
	$(PYTHON) scripts/report.py clean

help:
	@echo "make setup  Download a local LaTeX compiler (no administrator access)"
	@echo "make pdf    Compile main.tex to build/main.pdf"
	@echo "make view   Compile and open the PDF in your default viewer"
	@echo "make watch  Rebuild when report sources change (Ctrl+C to stop)"
	@echo "make check  Compile and check for unresolved references/layout warnings"
	@echo "make clean  Remove generated files in build/"
