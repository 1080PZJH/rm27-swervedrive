# ============================================================
# STM32H723 编译脚本 (GCC + Make)
# 用法:
#   .\build.ps1          - 全量编译
#   .\build.ps1 -Clean   - 清理后编译
# ============================================================

param(
    [switch]$Clean,
    [string]$Jobs = "8"
)

$ErrorActionPreference = "Stop"

# ---------- 工具链配置 ----------
$ToolchainDir = "D:/msys64/mingw64/bin"      # arm-none-eabi-gcc 所在目录
$Make        = "mingw32-make.exe"
$Target      = "Basic_Framework_MC02"
$BuildDir    = "build"

# 把工具链加入 PATH
if (-not ($env:PATH -split ';' -contains $ToolchainDir)) {
    $env:PATH = "$ToolchainDir;$env:PATH"
}

# 检查工具链
if (-not (Get-Command "arm-none-eabi-gcc.exe" -ErrorAction SilentlyContinue)) {
    Write-Host "[错误] 未找到 arm-none-eabi-gcc，请检查 `$ToolchainDir` 路径" -ForegroundColor Red
    exit 1
}

# 清理
if ($Clean) {
    Write-Host "`n>>> 清理编译输出..." -ForegroundColor Cyan
    & $Make GCC_PATH="$ToolchainDir" clean
}

# 编译
Write-Host "`n>>> 开始编译 $Target ..." -ForegroundColor Cyan
$sw = [System.Diagnostics.Stopwatch]::StartNew()

& $Make GCC_PATH="$ToolchainDir" "--jobs=$Jobs" all
if ($LASTEXITCODE -ne 0) {
    Write-Host "`n[失败] 编译出错 (退出码 $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}

$sw.Stop()

# 结果
Write-Host "`n[成功] 编译完成，耗时 $([math]::Round($sw.Elapsed.TotalSeconds,1)) 秒" -ForegroundColor Green
Write-Host "`n产物:"
foreach ($ext in @("elf", "hex", "bin", "map")) {
    $f = Join-Path $BuildDir "$Target.$ext"
    if (Test-Path $f) {
        $size = "{0,10:N0}" -f (Get-Item $f).Length
        Write-Host ("  {0}  {1} 字节" -f $size, $f)
    }
}

# 固件占用 (Flash/RAM)
& "arm-none-eabi-size.exe" "$BuildDir\$Target.elf" 2>$null
