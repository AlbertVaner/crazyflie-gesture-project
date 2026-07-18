$ErrorActionPreference = "Stop"

if (-not (Get-Command py -ErrorAction SilentlyContinue)) {
    Write-Error "No se encontró Python Launcher (py). Instala Python 3.11 y marca 'Add Python to PATH'."
}

py -3.11 -m venv .venv
& .\.venv\Scripts\Activate.ps1
python -m pip install --upgrade pip setuptools wheel
pip install -r requirements.txt

Write-Host ""
Write-Host "Instalación terminada." -ForegroundColor Green
Write-Host "Activa el entorno con: .\.venv\Scripts\Activate.ps1"
Write-Host "Prueba la cámara con: cd vision_campu; python test_camera.py"
