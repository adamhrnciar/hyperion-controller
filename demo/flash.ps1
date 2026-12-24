# SPDX-License-Identifier: GPL-3.0-or-later
# Loads the demo firmware into the board over USB.
$uf2 = Join-Path $PSScriptRoot '..\firmware\build\hyperion_demo.uf2'
if (-not (Test-Path $uf2)) { Write-Host "Missing $uf2. Build the firmware first (firmware/README.md)." -ForegroundColor Red; exit 1 }
$uf2 = (Resolve-Path $uf2).Path
$tool = Get-ChildItem "$env:USERPROFILE\.pico-sdk\picotool" -Recurse -Filter picotool.exe -ErrorAction SilentlyContinue |
    Select-Object -Last 1 -ExpandProperty FullName
if (-not $tool) { $tool = (Get-Command picotool -ErrorAction SilentlyContinue).Source }

Write-Host "Firmware: $uf2"
Write-Host 'Waiting for the board (2 minutes).'
Write-Host 'First flash: short BOOT (TP11) to GND (TP12) while plugging in USB. A blank board needs no short.'
$deadline = (Get-Date).AddMinutes(2)
while ((Get-Date) -lt $deadline) {
    $ids = @(Get-CimInstance Win32_PnPEntity | Where-Object { $_.DeviceID -like 'USB\VID_2E8A*' } | Select-Object -ExpandProperty DeviceID)
    if ($ids.Count) {
        Start-Sleep -Milliseconds 800
        if ($tool) {
            $a = @('load', '-v', '-x', $uf2)
            # Running firmware is asked to enter the bootloader first.
            if (-not ($ids -match 'PID_000F')) { $a += '-f' }
            & $tool @a
            if ($LASTEXITCODE -eq 0) { Write-Host 'Done. Click "Pripojit dosku" on the page.' -ForegroundColor Green; exit 0 }
        }
        $drive = Get-CimInstance Win32_LogicalDisk -Filter "VolumeName='RP2350'" | Select-Object -First 1
        if ($drive) {
            Copy-Item $uf2 "$($drive.DeviceID)\"
            Write-Host 'Copied to the RP2350 drive, the board restarts by itself.' -ForegroundColor Green
            exit 0
        }
        Write-Host 'Board found, but loading failed. Short TP11 to TP12 and plug it in again.' -ForegroundColor Yellow
        Start-Sleep -Seconds 4
    }
    Start-Sleep -Milliseconds 500
}
Write-Host 'No board found. Check that the cable carries data and that D+ and D- are not swapped.' -ForegroundColor Red
exit 1
