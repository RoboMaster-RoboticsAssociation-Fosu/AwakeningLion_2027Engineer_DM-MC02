# Reconnect only the WSLg channel for Ubuntu-24.04-E to the calling desktop.
# WSLg's VM and service GUIDs are local Hyper-V endpoints, never network addresses.
$ErrorActionPreference = 'Stop'
$session = (Get-Process -Id $PID).SessionId
if ($session -eq 0) { exit 1 }
$directory = Join-Path $env:ProgramFiles 'WSL'
$client = Join-Path $directory 'msrdc.exe'
$settings = Join-Path $directory 'wslg.rdp'
if (!(Test-Path -LiteralPath $client) -or !(Test-Path -LiteralPath $settings)) { exit 1 }

$wsl = Join-Path $env:WINDIR 'System32\wsl.exe'
$distro = 'Ubuntu-24.04-E'
$guid = '[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}'
$vm = (& $wsl -d $distro --exec wslinfo --vm-id -n | Out-String).Trim()
if ($vm -notmatch "^$guid$") { exit 1 }
$deadline = [DateTime]::UtcNow.AddSeconds(16)
do {
    # Weston records this distro's advertised provider when the display channel attaches.
    $lines = & $wsl -d $distro --exec grep -B1 appListProviderUniqueId: /mnt/wslg/weston.log
    $providers = [regex]::Matches(($lines -join [Environment]::NewLine), "(?im)appListProviderName:Ubuntu-24\.04-E\s*\n[^\n]*appListProviderUniqueId:($guid)")
    if ($providers.Count -gt 0) {
        $provider = $providers[$providers.Count - 1].Groups[1].Value
        $existing = Get-CimInstance Win32_Process -Filter "Name='msrdc.exe' AND SessionId=$session" |
            Where-Object { $_.ExecutablePath -eq $client -and $_.CommandLine -like "*/wslg /silent /v:$vm /hvsocketserviceid:$provider *" }
        if (!$existing) {
            $arguments = '/wslg /silent /v:{0} /hvsocketserviceid:{1} /plugin:WSLDVC_PACKAGE /wslgsharedmemorypath:WSL\{0}\wslg "{2}"' -f $vm,$provider,$settings
            Start-Process -FilePath $client -ArgumentList $arguments
        }
        # A background WSLg client can own this VM even after the desktop reconnect request.
        $background = Get-CimInstance Win32_Process -Filter "Name='msrdc.exe' AND SessionId=0" |
            Where-Object { $_.ExecutablePath -eq $client -and $_.CommandLine -like "*/wslg /silent /v:$vm *" }
        if ($background) { exit 2 }
        exit 0
    }
    Start-Sleep -Milliseconds 700
} while ([DateTime]::UtcNow -lt $deadline)
exit 1
