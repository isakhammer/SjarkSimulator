#!/usr/bin/env bash
set -euo pipefail

# Builds the latex document. The dependencies can be found in Dockerfile

LATEX_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT_DIR="$(cd "${LATEX_DIR}/.." && pwd)"

MAIN="${MAIN:-main}"
GENERATE_FIGURES="${GENERATE_FIGURES:-1}"
OUTPUT_PDF="${LATEX_DIR}/${MAIN}.pdf"

if [[ "${GENERATE_FIGURES}" != "0" ]]; then
  python3 "${LATEX_DIR}/scripts/generate_figures.py"
fi

# Clean stale build artifacts before compiling.
# This avoids failures when a previous Docker run produced read-only/root-owned files.
rm -f \
  "${LATEX_DIR}/${MAIN}.aux" \
  "${LATEX_DIR}/${MAIN}.log" \
  "${LATEX_DIR}/${MAIN}.out" \
  "${LATEX_DIR}/${MAIN}.toc" \
  "${LATEX_DIR}/${MAIN}.lof" \
  "${LATEX_DIR}/${MAIN}.fls" \
  "${LATEX_DIR}/${MAIN}.fdb_latexmk" \
  "${LATEX_DIR}/${MAIN}.synctex.gz" || true
if [[ -f "${OUTPUT_PDF}" ]]; then
  rm -f "${OUTPUT_PDF}" || true
  if [[ -f "${OUTPUT_PDF}" ]]; then
    ls -l "${OUTPUT_PDF}" >&2 || true
    echo "Cannot overwrite ${OUTPUT_PDF}. Fix ownership/permissions and retry." >&2
    exit 1
  fi
fi

if command -v latexmk >/dev/null 2>&1; then
  (cd "${LATEX_DIR}" && latexmk -pdf -interaction=nonstopmode -halt-on-error "${MAIN}.tex")
  (cd "${LATEX_DIR}" && latexmk -c "${MAIN}.tex")
else
  (cd "${LATEX_DIR}" && pdflatex -interaction=nonstopmode -halt-on-error "${MAIN}.tex")
  (cd "${LATEX_DIR}" && pdflatex -interaction=nonstopmode -halt-on-error "${MAIN}.tex")
  rm -f "${LATEX_DIR}/${MAIN}.aux" "${LATEX_DIR}/${MAIN}.log" "${LATEX_DIR}/${MAIN}.out" \
    "${LATEX_DIR}/${MAIN}.toc" "${LATEX_DIR}/${MAIN}.lof" "${LATEX_DIR}/${MAIN}.fls" \
    "${LATEX_DIR}/${MAIN}.fdb_latexmk" "${LATEX_DIR}/${MAIN}.synctex.gz"
fi
