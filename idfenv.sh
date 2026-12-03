#!/bin/bash
# ESP-IDF env for this project (system venv on PATH breaks IDF python; use clean env)
_V="/home/hermes/.hermes/tools/python-3.14.9+202****1021-linux-x64/bin"
unset VIRTUAL_ENV CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONHOME
export PATH="$_V:/usr/bin:/bin:$PATH"
. /home/hermes/esp/esp-idf/export.sh >/dev/null 2>&1
