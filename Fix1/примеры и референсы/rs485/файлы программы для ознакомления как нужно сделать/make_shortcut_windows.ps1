# Creates a desktop shortcut for the Modbus Sniffer GUI.
# Called by setup_windows.bat; parameters are passed automatically.
param(
    [Parameter(Mandatory = $true)][string]$PyExe,
    [Parameter(Mandatory = $true)][string]$ScriptPath,
    [Parameter(Mandatory = $true)][string]$WorkDir,
    [string]$Name = "Modbus Sniffer GUI",
    [switch]$ConsoleMode
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path -LiteralPath $PyExe))      { throw "python not found: $PyExe" }
if (-not (Test-Path -LiteralPath $ScriptPath)) { throw "script not found: $ScriptPath" }

# Normal mode: pythonw.exe = no black console window. Console mode: keep python.exe.
$target = $PyExe
if (-not $ConsoleMode) {
    $pyw = Join-Path (Split-Path -Parent $PyExe) "pythonw.exe"
    if (Test-Path -LiteralPath $pyw) { $target = $pyw }
}

$desktop = [Environment]::GetFolderPath("Desktop")
$lnkPath = Join-Path $desktop ($Name + ".lnk")

$ws = New-Object -ComObject WScript.Shell
$sc = $ws.CreateShortcut($lnkPath)
$sc.TargetPath       = $target
$sc.Arguments        = '"' + $ScriptPath + '" --gui'
$sc.WorkingDirectory = $WorkDir
$sc.IconLocation     = ($target + ",0")
$sc.Description      = "Modbus RTU / RS-485 sniffer (passive, listen only)"
$sc.Save()

Write-Host ("OK: " + $lnkPath)
