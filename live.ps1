# Live position readout over the Atmel-ICE (gdb breakpoint each control tick). Ctrl+C to stop.
$elf = Join-Path $PSScriptRoot 'flapctl.elf'
$gdb = 'C:\Program Files (x86)\Atmel\Studio\7.0\toolchain\avr8\avr8-gnu-toolchain\bin\avr-gdb.exe'
$srv = Start-Process "$env:APPDATA\Python\Python313\Scripts\pyavrocd.exe" `
    -ArgumentList "-d attiny814 -t atmelice -i updi -F 20000000 -a -e `"$elf`"" `
    -NoNewWindow -PassThru -RedirectStandardError "$env:TEMP\pyavrocd.log" -RedirectStandardOutput "$env:TEMP\pyavrocd.out"
Start-Sleep -Seconds 4
try { & $gdb -batch -nx -x (Join-Path $PSScriptRoot 'live.gdb') $elf 2>$null }
finally { Stop-Process -Id $srv.Id -Force -ErrorAction SilentlyContinue }
