$TOOLCHAIN = $env:OO_PS4_TOOLCHAIN
if (-not $TOOLCHAIN) { $TOOLCHAIN = [System.Environment]::GetEnvironmentVariable("OO_PS4_TOOLCHAIN", "User") }
if (-not $TOOLCHAIN) { $TOOLCHAIN = "C:/OpenOrbis" }
if (-not (Test-Path "$TOOLCHAIN/link.x") -and (Test-Path "$TOOLCHAIN/PS4Toolchain/link.x")) {
    $TOOLCHAIN = "$TOOLCHAIN/PS4Toolchain"
}
if (-not (Test-Path "$TOOLCHAIN/link.x")) {
    Write-Error "OpenOrbis toolchain not found at '$TOOLCHAIN'. Set OO_PS4_TOOLCHAIN to your PS4Toolchain folder."
    exit 1
}
$env:OO_PS4_TOOLCHAIN = $TOOLCHAIN

if (-not (Get-Command clang -ErrorAction SilentlyContinue) -and (Test-Path "C:/Program Files/LLVM/bin/clang.exe")) {
    $env:PATH = "C:\Program Files\LLVM\bin;$env:PATH"
}

$PROJECT = $PSScriptRoot
if (-not (Test-Path "$PROJECT/obj")) { New-Item -ItemType Directory -Path "$PROJECT/obj" | Out-Null }
if (-not (Test-Path "$PROJECT/bin")) { New-Item -ItemType Directory -Path "$PROJECT/bin" | Out-Null }

$CFLAGS = @(
    "--target=x86_64-pc-freebsd12-elf",
    "-fPIC",
    "-mno-red-zone",
    "-funwind-tables",
    "-fno-delete-null-pointer-checks",
    "-c",
    "-Wall",
    "-isysroot", $TOOLCHAIN,
    "-isystem", "$TOOLCHAIN/include",
    "-isystem", "$TOOLCHAIN/include/orbis/_types",
    "-I$PROJECT/include",
    "-D__PS4__",
    "-D__ORBIS__"
)

Write-Host "=== Compiling DualSensePS4 ==="
$srcFiles = @(
    "$PROJECT/src/daemon_syscalls.c",
    "$PROJECT/src/main.c",
    "$PROJECT/src/vpad.c",
    "$PROJECT/src/log.c",
    "$PROJECT/src/bt_driver.c"
)

$objFiles = @()
foreach ($f in $srcFiles) {
    $name = [System.IO.Path]::GetFileNameWithoutExtension($f)
    $obj = "$PROJECT/obj/$name.o"
    $objFiles += $obj
    Write-Host "  Compiling src/$name.c -> obj/$name.o"
    & clang @CFLAGS -o $obj $f
    if ($LASTEXITCODE -ne 0) {
        Write-Error "Failed to compile $f"
        exit 1
    }
}

Write-Host "=== Linking bin/dualsenseps4.elf ==="
$LDFLAGS = @(
    "-m", "elf_x86_64",
    "-pie",
    "--script", "$TOOLCHAIN/link.x",
    "--eh-frame-hdr",
    "-L$TOOLCHAIN/lib"
)

$ELF = "$PROJECT/bin/dualsenseps4.elf"
$BIN = "$PROJECT/bin/dualsenseps4.bin"

& ld.lld @LDFLAGS -o $ELF @objFiles -lc -lkernel
if ($LASTEXITCODE -ne 0) {
    Write-Error "Failed to link DualSensePS4 ELF!"
    exit 1
}

Copy-Item $ELF $BIN -Force
Write-Host "=== Build Complete: bin/dualsenseps4.bin ($((Get-Item $BIN).Length) bytes) ==="
