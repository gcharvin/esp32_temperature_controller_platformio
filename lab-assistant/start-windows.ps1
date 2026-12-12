param(
    [switch]$Install,
    [switch]$InstallShortcut,
    [switch]$NoWindow
)

$ErrorActionPreference = 'Stop'
$distribution = 'Ubuntu-24.04'
$dockerPrefix = @()
$edge = Join-Path ${env:ProgramFiles(x86)} 'Microsoft\Edge\Application\msedge.exe'
if (-not (Test-Path -LiteralPath $edge)) {
    $edge = Join-Path $env:ProgramFiles 'Microsoft\Edge\Application\msedge.exe'
}

function Test-Docker {
    param([string[]]$Prefix)
    $ErrorActionPreference = 'Continue'
    & wsl.exe -d $distribution --exec @Prefix docker info --format '{{.ServerVersion}}' 2>$null | Out-Null
    return $LASTEXITCODE -eq 0
}

function Invoke-Compose {
    param([string[]]$Command)
    $ErrorActionPreference = 'Continue'
    & wsl.exe -d $distribution --cd $PSScriptRoot --exec @dockerPrefix docker compose -f compose.yaml @Command
    if ($LASTEXITCODE -ne 0) {
        throw "Docker Compose could not run '$($Command -join ' ')'."
    }
}

function Get-WindowsUv {
    $command = Get-Command uv.exe -ErrorAction SilentlyContinue
    if ($command) { return $command.Source }
    foreach ($directory in @(
        (Join-Path $env:LOCALAPPDATA 'Microsoft\WinGet\Links'),
        (Join-Path $env:ProgramFiles 'WinGet\Links'),
        (Join-Path $env:USERPROFILE '.local\bin')
    )) {
        $candidate = Join-Path $directory 'uv.exe'
        if (Test-Path -LiteralPath $candidate) { return $candidate }
    }
}

function Install-SerialDependencies {
    $uv = Get-WindowsUv
    if (-not $uv) {
        $winget = Get-Command winget.exe -ErrorAction SilentlyContinue
        if (-not $winget) { throw 'Install uv from https://docs.astral.sh/uv/getting-started/installation/ and rerun setup.' }
        Write-Host 'Installing uv for the Windows serial relay...'
        & $winget.Source install --id astral-sh.uv --exact --source winget --scope user --accept-package-agreements --accept-source-agreements
        if ($LASTEXITCODE -ne 0) { throw 'WinGet could not install uv. See the WinGet output above.' }
        $uv = Get-WindowsUv
        if (-not $uv) { throw 'Open a new PowerShell window to load uv and rerun setup.' }
    }
    Write-Host 'Preparing Python and pySerial for the Windows serial relay...'
    & $uv run --quiet --no-project --python 3.12 --with pyserial==3.5 python -c 'import serial'
    if ($LASTEXITCODE -ne 0) { throw 'uv could not prepare the Windows serial relay. See the uv output above.' }
}

function Test-SerialRelay {
    param([string]$Metadata, [string]$RelayUrl)
    if (-not (Test-Path -LiteralPath $Metadata)) { return $false }
    try {
        $connection = Get-Content -LiteralPath $Metadata -Raw | ConvertFrom-Json
        if ($connection.url -ne $RelayUrl) { return $false }
        $headers = @{ Authorization = 'Bearer ' + $connection.token }
        $null = Invoke-WebRequest -UseBasicParsing -Uri "$RelayUrl/ports" -Headers $headers -TimeoutSec 1
        return $true
    } catch {
        return $false
    }
}

function Start-SerialRelay {
    $route = & wsl.exe -d $distribution --exec ip -4 route show default
    $match = [regex]::Match(($route -join " "), '^default via (?<gateway>[0-9.]+) ')
    if (-not $match.Success) { throw 'The Windows serial relay requires the WSL 2 virtual network in NAT mode.' }
    $gateway = $match.Groups['gateway'].Value
    $adapter = Get-NetIPAddress -IPAddress $gateway -AddressFamily IPv4 -ErrorAction SilentlyContinue
    if ($adapter.InterfaceAlias -notlike 'vEthernet (WSL*') {
        throw 'The WSL virtual network adapter is unavailable for the serial relay.'
    }

    $runtime = Join-Path $PSScriptRoot '.runtime'
    $metadata = Join-Path $runtime 'serial-relay.json'
    $relayUrl = "http://${gateway}:18125"
    if (Test-SerialRelay -Metadata $metadata -RelayUrl $relayUrl) { return }
    $uv = Get-WindowsUv
    if (-not $uv) { throw 'Run start-windows.ps1 -Install to prepare the Windows serial relay.' }
    $agent = Join-Path $PSScriptRoot 'windows_serial_agent.py'
    $arguments = 'run --no-project --python 3.12 --with pyserial==3.5 "{0}" --bind {1} --runtime "{2}"' -f $agent, $gateway, $runtime
    $null = New-Item -ItemType Directory -Path $runtime -Force
    $log = Join-Path $runtime 'serial-relay.stderr.log'
    $process = Start-Process -FilePath $uv -ArgumentList $arguments -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -RedirectStandardError $log -PassThru
    $deadline = (Get-Date).AddSeconds(25)
    while ((Get-Date) -lt $deadline) {
        if (Test-SerialRelay -Metadata $metadata -RelayUrl $relayUrl) { return }
        if ($process.HasExited) { break }
        Start-Sleep -Milliseconds 250
    }
    throw "The Windows serial relay did not respond. See $log"
}

function Install-Shortcuts {
    $shell = New-Object -ComObject WScript.Shell
    $powershell = Join-Path $env:SystemRoot 'System32\WindowsPowerShell\v1.0\powershell.exe'
    $arguments = '-NoLogo -NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File "{0}"' -f $PSCommandPath
    foreach ($folder in @('DesktopDirectory', 'Programs')) {
        $destination = Join-Path ([Environment]::GetFolderPath($folder)) 'Lab Assistant.lnk'
        $shortcut = $shell.CreateShortcut($destination)
        if ((Test-Path -LiteralPath $destination) -and $shortcut.Arguments -ne $arguments) {
            throw "A different Lab Assistant shortcut already exists at $destination."
        }
        $shortcut.TargetPath = $powershell
        $shortcut.Arguments = $arguments
        $shortcut.WorkingDirectory = $PSScriptRoot
        $shortcut.Description = 'Start Lab Assistant, its Windows serial relay and ESPHome Device Builder'
        if (Test-Path -LiteralPath $edge) {
            $shortcut.IconLocation = "$edge,0"
        }
        $shortcut.Save()
        Write-Output $destination
    }
}

function Confirm-ContainerSerialRelay {
    $probe = @'
from custom_components.lab_assistant.serial_relay import relay_request

ports = relay_request("ports")
names = ", ".join(port["port"] for port in ports)
print(f"Windows serial relay ready. Detected ports: {names}" if names else
      "Windows serial relay ready. No serial ports are connected yet.")
'@
    $probeCommand = @('exec', '-T', '-w', '/config', 'homeassistant', 'python3', '-')
    $probe | & wsl.exe -d $distribution --cd $PSScriptRoot --exec @dockerPrefix docker compose -f compose.yaml @probeCommand
    if ($LASTEXITCODE -ne 0) {
        throw 'Home Assistant could not reach the Windows serial relay. See the Windows setup section in lab-assistant/README.md.'
    }
}

function Wait-ForWebPage {
    param([string]$Url, [string]$Name)
    $deadline = (Get-Date).AddSeconds(90)
    do {
        try {
            $null = Invoke-WebRequest -UseBasicParsing -Uri $Url -TimeoutSec 3
            return
        } catch {
            Start-Sleep -Seconds 1
        }
    } while ((Get-Date) -lt $deadline)
    throw "$Name did not respond at $Url."
}

try {
    if ($InstallShortcut -and -not $Install) {
        Install-Shortcuts
        return
    }

    if ($Install) {
        & wsl.exe -d $distribution --exec docker compose version
        if ($LASTEXITCODE -ne 0) { throw 'Install Ubuntu 24.04 in WSL 2, Docker Engine and Docker Compose before running setup. See lab-assistant/README.md.' }
    }

    $dockerReady = Test-Docker -Prefix $dockerPrefix
    if (-not $dockerReady) {
        $dockerPrefix = @('sudo', '-n')
        $dockerReady = Test-Docker -Prefix $dockerPrefix
    }
    if (-not $dockerReady) {
        $init = & wsl.exe -d $distribution --exec ps -p 1 -o comm=
        if ($init -eq 'systemd') {
            & wsl.exe -d $distribution --exec sudo -n systemctl start docker
        } else {
            & wsl.exe -d $distribution --exec sudo -n sh -c 'nohup dockerd </dev/null >/tmp/lab-assistant-dockerd.log 2>&1 &'
        }
        if ($LASTEXITCODE -ne 0) { throw 'Start Docker in Ubuntu WSL and make it accessible from your Ubuntu account, then retry.' }
        $deadline = (Get-Date).AddSeconds(25)
        do {
            Start-Sleep -Seconds 1
            $dockerReady = Test-Docker -Prefix $dockerPrefix
        } until ($dockerReady -or (Get-Date) -ge $deadline)
        if (-not $dockerReady) { throw 'Docker did not start in Ubuntu WSL.' }
    }

    if ($Install) {
        Install-SerialDependencies
        Start-SerialRelay
    } else {
        try {
            Start-SerialRelay
        } catch {
            Write-Warning "Windows port detection is unavailable. $($_.Exception.Message)"
        }
    }

    $existing = Invoke-Compose -Command @('ps', '--all', '--quiet', 'homeassistant')
    if ($existing) {
        # Starting the existing container keeps any serial device mapping.
        Invoke-Compose -Command @('start', 'homeassistant')
        Invoke-Compose -Command @('up', '-d', 'esphome')
    } else {
        Invoke-Compose -Command @('up', '-d', 'homeassistant', 'esphome')
    }

    $binding = Invoke-Compose -Command @('port', 'homeassistant', '8123')
    if ($binding -notmatch ':(?<port>\d+)$') { throw 'Could not find the Lab Assistant web port.' }
    $url = "http://127.0.0.1:$($Matches.port)/lab-assistant/home"
    Wait-ForWebPage -Url $url -Name 'Lab Assistant'

    if ($Install) {
        $binding = Invoke-Compose -Command @('port', 'esphome', '6052')
        if ($binding -notmatch ':(?<port>\d+)$') { throw 'Could not find the ESPHome Device Builder web port.' }
        $builderUrl = "http://127.0.0.1:$($Matches.port)/"
        Wait-ForWebPage -Url $builderUrl -Name 'ESPHome Device Builder'
        Write-Host "ESPHome Device Builder ready at $builderUrl"
        Confirm-ContainerSerialRelay
        Install-Shortcuts
    }

    if ($NoWindow) {
        Write-Output $url
    } elseif (Test-Path -LiteralPath $edge) {
        Start-Process -FilePath $edge -ArgumentList "--app=$url"
    } else {
        Start-Process $url
    }
} catch {
    if ($NoWindow -or $Install -or $InstallShortcut) { throw }
    Add-Type -AssemblyName System.Windows.Forms
    [void][System.Windows.Forms.MessageBox]::Show(
        $_.Exception.Message, 'Lab Assistant', 'OK', 'Error'
    )
    exit 1
}
