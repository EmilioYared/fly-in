PYTHON		= python3
VENV		= .venv
VENV_PY		= $(VENV)/bin/python
MAP			?=

MYPY_FLAGS	= --warn-return-any --warn-unused-ignores --ignore-missing-imports \
			  --disallow-untyped-defs --check-untyped-defs

.PHONY: all install run debug clean lint lint-strict

all: run

install:
	$(PYTHON) -m venv $(VENV)
	$(VENV_PY) -m pip install --upgrade pip
	$(VENV_PY) -m pip install -r requirements.txt

run:
	$(PYTHON) fly_in.py $(MAP)

debug:
	$(PYTHON) -m pdb fly_in.py $(MAP)

clean:
	find . -type d -name "__pycache__" -prune -exec rm -rf {} +
	rm -rf .mypy_cache

lint:
	$(VENV_PY) -m flake8 .
	$(VENV_PY) -m mypy . $(MYPY_FLAGS)

lint-strict:
	$(VENV_PY) -m flake8 .
	$(VENV_PY) -m mypy . --strict
