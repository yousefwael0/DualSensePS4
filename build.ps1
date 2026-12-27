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
    "-O2",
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
    "-I$PROJECT/third_party/opus/include",
    "-I$PROJECT/third_party/opus/celt",
    "-D__PS4__",
    "-D__ORBIS__",
    "-DOPUS_BUILD",
    "-DFIXED_POINT"
)

Write-Host "=== Compiling DualSensePS4 ==="
$srcFiles = @(
    "$PROJECT/src/daemon_syscalls.c",
    "$PROJECT/src/log.c",
    "$PROJECT/src/kernel.c",
    "$PROJECT/src/dualsense_proto.c",
    "$PROJECT/src/bt_kernel.c",
    "$PROJECT/src/bt_audio.c",
    "$PROJECT/src/vpad.c",
    "$PROJECT/src/bt_driver.c",
    "$PROJECT/src/main.c"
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

Write-Host "=== Compiling minimal Xiph Opus CELT encoder ==="
if (-not (Test-Path "$PROJECT/obj/opus")) { New-Item -ItemType Directory -Path "$PROJECT/obj/opus" | Out-Null }
$OPUS_CFLAGS = @(
    "--target=x86_64-pc-freebsd12-elf",
    "-O2",
    "-fPIC",
    "-mno-red-zone",
    "-ffunction-sections",
    "-fdata-sections",
    "-fno-delete-null-pointer-checks",
    "-c",
    "-w",
    "-isysroot", $TOOLCHAIN,
    "-isystem", "$TOOLCHAIN/include",
    "-isystem", "$TOOLCHAIN/include/orbis/_types",
    "-I$PROJECT/third_party/opus/include",
    "-I$PROJECT/third_party/opus/celt",
    "-D__PS4__",
    "-D__ORBIS__",
    "-DOPUS_BUILD",
    "-DFIXED_POINT",
    "-DVAR_ARRAYS",
    "-DDISABLE_FLOAT_API"
)

$opusFiles = @(
    "bands.c", "celt.c", "celt_encoder.c", "celt_lpc.c", "cwrs.c",
    "entcode.c", "entdec.c", "entenc.c", "kiss_fft.c", "laplace.c",
    "mathops.c", "mdct.c", "modes.c", "pitch.c", "quant_bands.c",
    "rate.c", "vq.c"
)
foreach ($f in $opusFiles) {
    $srcPath = "$PROJECT/third_party/opus/celt/$f"
    $name = [System.IO.Path]::GetFileNameWithoutExtension($f)
    $obj = "$PROJECT/obj/opus/$name.o"
    $objFiles += $obj
    if (-not (Test-Path $obj) -or (Get-Item $srcPath).LastWriteTime -gt (Get-Item $obj).LastWriteTime) {
        Write-Host "  Compiling opus/celt/$f -> obj/opus/$name.o"
        & clang @OPUS_CFLAGS -o $obj $srcPath
        if ($LASTEXITCODE -ne 0) {
            Write-Error "Failed to compile $srcPath"
            exit 1
        }
    }
}

Write-Host "=== Linking bin/dualsenseps4.elf ==="
$LDFLAGS = @(
    "-m", "elf_x86_64",
    "-pie",
    "--gc-sections",
    "--strip-all",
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
