"""Compatibilidad temporal con el nombre histórico del script.

Usa `control_gestos_legacy.py` en nuevas ejecuciones.
"""
from runpy import run_path
from pathlib import Path

run_path(str(Path(__file__).with_name("control_gestos_legacy.py")), run_name="__main__")
