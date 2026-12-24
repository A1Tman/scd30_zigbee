# Builds and runs the tests that need no hardware. Requires gcc on PATH.
$ErrorActionPreference = "Stop"

$Root = Split-Path -Parent $PSScriptRoot
$OutDir = Join-Path $Root "build\host-tests"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$Exe = Join-Path $OutDir "ota_parser_host_test.exe"
$Ota = Join-Path $Root "main\components\zigbee_ota"

gcc -std=c11 -Wall -Wextra -Werror -I $Ota "$Root\tests\ota_parser_host_test.c" "$Ota\ota_element_parser.c" -o $Exe
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& $Exe
exit $LASTEXITCODE
