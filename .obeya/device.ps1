# Talks to a Calliope mini 3 connected over USB (its DAPLink interface, USB vendor 0D28).
#
#   pwsh -File .obeya/device.ps1 flash [hex]          copies the hex (default build/obeya/main/MICROBIT.hex)
#                                                    onto the mini's MINI drive and waits until the
#                                                    mini has taken it
#   pwsh -File .obeya/device.ps1 serial [seconds]     prints the mini's serial output (115200 baud)
#                                                    for that long (default 10), then exits
#
# A Calliope mini 2 (J-Link, vendor 1366) also shows a drive named MINI: it is never used.
param(
    [Parameter(Mandatory = $true)][ValidateSet('flash', 'serial')][string]$Command,
    [string]$Arg
)
$ErrorActionPreference = 'Stop'

function Find-Mini3Drive {
    foreach ($v in Get-Volume | Where-Object { $_.DriveLetter -and $_.FileSystemLabel -eq 'MINI' }) {
        $details = "$($v.DriveLetter):\DETAILS.TXT"
        if ((Test-Path $details) -and ((Get-Content $details -Raw) -match 'DAPLink')) { return "$($v.DriveLetter):\" }
    }
    throw 'No Calliope mini 3 found: no drive MINI with DAPLink in its DETAILS.TXT. Is it connected over USB?'
}

function Find-Mini3Port {
    $dev = Get-CimInstance Win32_PnPEntity | Where-Object { $_.DeviceID -match 'VID_0D28' -and $_.Name -match '\((COM\d+)\)' } | Select-Object -First 1
    if (-not $dev) { throw 'No serial port of a Calliope mini 3 (USB vendor 0D28) found.' }
    [void]($dev.Name -match '\((COM\d+)\)')
    return $Matches[1]
}

switch ($Command) {
    'flash' {
        $hex = if ($Arg) { $Arg } else { Join-Path $PSScriptRoot '../build/obeya/main/MICROBIT.hex' }
        if (-not (Test-Path $hex)) { throw "No hex at ${hex}: build it first (wsl.exe -e bash -lc 'bash .obeya/build.sh main')." }
        $drive = Find-Mini3Drive
        Write-Output "flashing $hex onto the Calliope mini 3 at $drive"
        Copy-Item $hex (Join-Path $drive 'MICROBIT.HEX')
        # The drive goes away while the mini flashes and comes back once it is done.
        $deadline = (Get-Date).AddSeconds(60)
        Start-Sleep -Seconds 3
        while ((Get-Date) -lt $deadline) {
            try { $back = Find-Mini3Drive } catch { $back = $null }
            if ($back) { break }
            Start-Sleep -Milliseconds 500
        }
        if (-not $back) { throw 'The mini did not come back within 60 s after flashing.' }
        $fail = Join-Path $back 'FAIL.TXT'
        if (Test-Path $fail) { throw "Flashing failed: $(Get-Content $fail -Raw)" }
        Write-Output 'flashed; the program runs'
    }
    'serial' {
        $seconds = if ($Arg) { [int]$Arg } else { 10 }
        $name = Find-Mini3Port
        $port = New-Object System.IO.Ports.SerialPort $name, 115200, 'None', 8, 'One'
        $port.ReadTimeout = 500
        $port.Open()
        $port.DiscardInBuffer()
        Write-Output "reading $name for $seconds s"
        $deadline = (Get-Date).AddSeconds($seconds)
        try {
            while ((Get-Date) -lt $deadline) {
                try { Write-Output ($port.ReadLine().TrimEnd("`r")) } catch [System.TimeoutException] { }
            }
        } finally { $port.Close() }
    }
}
