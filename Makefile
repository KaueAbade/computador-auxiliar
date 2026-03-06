.PHONY: run venv clean help

help:
	@echo "Available targets:"
	@echo "  make venv   - Cria o ambiente virtual usando uv"
	@echo "  make run    - Executa src/main.py"
	@echo "  make clean  - Remove o ambiente virtual e arquivos de build"

venv:
	uv venv
	VIRTUAL_ENV=$(CURDIR)/.venv bash tools/opencv2_install.sh

run:
	@if [ ! -d "$(CURDIR)/.venv" ]; then \
		echo "Ambiente virtual não encontrado. Criando..."; \
		make venv; \
	fi
	@uv run python src/main.py

clean:
	@rm -rf .venv
	@rm -rf build dist *.egg-info
	@find . -type d -name __pycache__ -exec rm -rf {} + 2>/dev/null || true
	@find . -type f -name "*.pyc" -delete