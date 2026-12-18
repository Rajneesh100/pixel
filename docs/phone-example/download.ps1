# Re-downloads every file used for the Redmi 4 / 4X (santoni) build and verifies its checksum.
# Usage: .\download.ps1            (everything, ~3.3 GB)
#        .\download.ps1 -SkipStock (skip the 1.9 GB stock MIUI restore image)
param([switch]$SkipStock)
$ErrorActionPreference = "Stop"

$lineage = "https://download.lineage.microg.org/Mi8937"
$build = "lineage-23.2-20260812-microG-Mi8937"
$stockName = "santoni_global_images_V11.0.2.0.NAMMIXM_20191107.0000.00_7.1_global_99c087db02.tgz"

$files = @(
    @{ Dir = "lineage"; Name = "$build.zip"; Algo = "SHA256"; Hash = "bbc593c982c960c2ee3b88a67c32391f58b8030983235437d5214088257b7613"; Url = "$lineage/$build.zip" }
    @{ Dir = "lineage"; Name = "$build-recovery.img"; Algo = "SHA256"; Hash = "c013974586c896ff7e850ec9b4458150d9c54a85dc0d104e3af406cca58ddc14"; Url = "$lineage/$build-recovery.img" }
    @{ Dir = "lineage"; Name = "$build-boot.img"; Algo = "SHA256"; Hash = "af37a811ea09512a7319292c0ddf343f754bb05b51662c18548d9f3842df0244"; Url = "$lineage/$build-boot.img" }
    @{ Dir = "apks"; Name = "Magisk-v31.1.apk"; Algo = "SHA256"; Hash = "89cefac0a318afa39fb3880c45c87b036c05bc1ebf02a7a715b7f8d7c26ac6e7"; Url = "https://github.com/topjohnwu/Magisk/releases/download/v31.1/Magisk-v31.1.apk" }
    @{ Dir = "apks"; Name = "termux-app_v0.118.3+github-debug_arm64-v8a.apk"; Algo = "SHA256"; Hash = "72fdb596045116bf5ba1b5bdf5b26fddb9acc0bd074ad9f2da9eb0ae85e83a4e"; Url = "https://github.com/termux/termux-app/releases/download/v0.118.3/termux-app_v0.118.3%2Bgithub-debug_arm64-v8a.apk" }
    @{ Dir = "tools"; Name = "miflash_unlock_en_7.6.727.43.zip"; Algo = "SHA256"; Hash = "6bb390bddaaff3e75a6a2b1ecafa3f49bf6e4d93747302a6870698fb26285a32"; Url = "https://miuirom.xiaomi.com/rom/u1106245679/7.6.727.43/miflash_unlock_en_7.6.727.43.zip" }
    @{ Dir = "apks"; Name = "termux-widget-app_v0.15.0+github.debug.apk"; Algo = "SHA256"; Hash = "780ae459be479bedef2146eb00f7bc79f2a4f89dba2bffa7b55c470165bc66ed"; Url = "https://github.com/termux/termux-widget/releases/download/v0.15.0/termux-widget-app_v0.15.0%2Bgithub.debug.apk" }
    @{ Dir = "tools\tailscale"; Name = "tailscale_1.104.4_arm64.tgz"; Algo = "SHA256"; Hash = "a1c249ce6bdebef62e1ae3b997595555bce2ae4709bf95a718e9ca7a129dad7e"; Url = "https://pkgs.tailscale.com/stable/tailscale_1.104.4_arm64.tgz" }
)
if (-not $SkipStock) {
    $files += @{ Dir = "stock-rom"; Name = $stockName; Algo = "MD5"; Hash = "99c087db0295135d3f8230ee9093ecbd"; Url = "https://bkt-sgp-miui-ota-update-alisgp.oss-ap-southeast-1.aliyuncs.com/V11.0.2.0.NAMMIXM/$stockName" }
}

foreach ($f in $files) {
    $dir = Join-Path $PSScriptRoot $f.Dir
    New-Item -ItemType Directory -Force $dir | Out-Null
    $out = Join-Path $dir $f.Name
    if (-not (Test-Path $out)) {
        Write-Host "Downloading $($f.Name)"
        curl.exe -L --retry 5 -C - -s -S -o $out $f.Url
    }
    $actual = (Get-FileHash -Algorithm $f.Algo $out).Hash.ToLower()
    if ($actual -eq $f.Hash) { Write-Host "OK        $($f.Name)" }
    else { Write-Warning "MISMATCH  $($f.Name) (expected $($f.Hash), got $actual)" }
}

$unlockZip = Join-Path $PSScriptRoot "tools\miflash_unlock_en_7.6.727.43.zip"
if (-not (Test-Path (Join-Path $PSScriptRoot "tools\MiUnlock"))) { Expand-Archive $unlockZip (Join-Path $PSScriptRoot "tools\MiUnlock") }
$tsDir = Join-Path $PSScriptRoot "tools\tailscale"
if (-not (Test-Path (Join-Path $tsDir "tailscale_1.104.4_arm64"))) { tar -xzf (Join-Path $tsDir "tailscale_1.104.4_arm64.tgz") -C $tsDir }
if (-not $SkipStock) { tar -xzf (Join-Path $PSScriptRoot "stock-rom\$stockName") -C (Join-Path $PSScriptRoot "stock-rom") }
