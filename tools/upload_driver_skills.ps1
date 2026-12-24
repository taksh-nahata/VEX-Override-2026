# builds the driver skills program (the normal code with DRIVER_SKILLS defined: opcontrol starts by toggling to red and raising the lift to 4.1 in)
# and uploads it to brain slot 2. the normal program stays in slot 1 (upload that one from VS Code as usual). run it from anywhere:  powershell -File tools\upload_driver_skills.ps1
$b = "$env:APPDATA\Code\User\globalStorage\sigbots.pros\install"
$env:PATH = "$b\pros-toolchain-windows\usr\bin;$b\pros-toolchain-windows\bin;$b\pros-cli-windows;$env:PATH"
Set-Location (Split-Path $PSScriptRoot)
$env:DRIVER_SKILLS = "1"
(Get-Item src\main.cpp).LastWriteTime = Get-Date   # main.o is rebuilt with the flag
make -j8
if ($LASTEXITCODE -eq 0) { pros upload --slot 2 --name "Driver Skills" --after none }
Remove-Item Env:DRIVER_SKILLS
(Get-Item src\main.cpp).LastWriteTime = Get-Date   # and rebuilt again without it the next time you build normally
