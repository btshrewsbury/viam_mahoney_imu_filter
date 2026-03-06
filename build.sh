#!/bin/sh
cd `dirname $0`

VENV_NAME="venv"
PYTHON="$VENV_NAME/bin/python"

sh ./setup.sh

if ! $PYTHON -m pip install pyinstaller -Uqq; then
    exit 1
fi

$PYTHON -m PyInstaller --onefile --hidden-import="googleapiclient" src/main.py

tar -czvf dist/archive.tar.gz meta.json ./dist/main
