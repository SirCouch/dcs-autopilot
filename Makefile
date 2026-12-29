.PHONY: format lint typehint test test-fast smoke checklist

PYTHON ?= uv run python

format:
	uv run ruff format --check src/ tests/

lint:
	uv run ruff check .

typehint:
	uv run mypy src/dcs_ai_pilot/planner.py src/dcs_ai_pilot/runtime.py src/dcs_ai_pilot/typesafe_advisor.py src/dcs_ai_pilot/diagnostic_advisor.py src/dcs_ai_pilot/advisory_matrix.py src/dcs_ai_pilot/approach_facts.py src/dcs_ai_pilot/landing_policy.py src/dcs_ai_pilot/safety.py src/dcs_ai_pilot/pid.py

test-fast:
	PYTHONPATH=.:src:tests $(PYTHON) -m unittest tests/test_planner.py tests/test_runtime.py tests/test_approach_facts.py tests/test_diagnostic_advisor.py tests/test_diagnostic_integration.py tests/test_typesafe_advisor.py tests/test_landing_policy.py tests/test_landing_decisions.py tests/test_pid.py tests/test_control.py tests/test_protocol.py

test:
	PYTHONPATH=.:src:tests $(PYTHON) -m unittest discover -s tests -v

smoke:
	PYTHONPATH=src $(PYTHON) -m dcs_ai_pilot demo
	PYTHONPATH=src $(PYTHON) -m dcs_ai_pilot doctor
	PYTHONPATH=src $(PYTHON) scripts/probe_mcp.py

checklist: lint typehint test-fast smoke
