param(
    [ValidateSet('Operator', 'EnableWsl', 'UpdateWsl', 'Firewall')]
    [string]$Stage = 'Operator',
    [string]$RobotAddress,
    [ValidateRange(0, 232)]
    [int]$DomainId = 0
)

$ErrorActionPreference = 'Stop'
$wsl = Join-Path $env:WINDIR 'System32\wsl.exe'
$project = Split-Path -Parent $PSScriptRoot
$utf8 = New-Object System.Text.UTF8Encoding($false)

function Invoke-Wsl {
    param([string[]]$Arguments, [int[]]$AllowedExitCodes = @(0))
    & $wsl @Arguments
    $script:WslExit = $LASTEXITCODE
    if ($WslExit -notin $AllowedExitCodes) {
        throw "WSL command failed (exit $WslExit): wsl $($Arguments -join ' ')"
    }
}

function Invoke-AdministratorStage {
    param([string]$Name, [string]$ExtraArguments = '')
    $arguments = ('-NoProfile -ExecutionPolicy RemoteSigned -File "{0}" -Stage {1} {2}' -f
        $PSCommandPath, $Name, $ExtraArguments)
    $process = Start-Process -FilePath (Join-Path $PSHOME 'powershell.exe') -ArgumentList $arguments `
        -Verb RunAs -Wait -PassThru
    if ($process.ExitCode -ne 0) {
        throw "Windows administrator step '$Name' failed (exit $($process.ExitCode))."
    }
}

function Test-RobotAddress {
    param([string]$Address)
    $parsed = $null
    return ($Address -match '^([0-9]{1,3}\.){3}[0-9]{1,3}$' -and
        [System.Net.IPAddress]::TryParse($Address, [ref]$parsed) -and
        $parsed.ToString() -eq $Address -and
        $parsed.GetAddressBytes()[0] -gt 0 -and
        $parsed.GetAddressBytes()[0] -lt 224 -and
        $parsed.GetAddressBytes()[0] -ne 127)
}

function Set-DdsFirewall {
    if (!(Test-RobotAddress $RobotAddress)) {
        throw 'Enter the crawler IPv4 address in dotted decimal format.'
    }
    if (!(Get-Command New-NetFirewallHyperVRule -ErrorAction SilentlyContinue)) {
        throw 'Install the latest Windows 11 updates for WSL Hyper-V firewall support, then rerun setup.'
    }

    # Fast DDS default RTPS port base and ROS domain gain.
    $firstPort = 7400 + 250 * $DomainId
    $ports = "$firstPort-$($firstPort + 249)"
    $name = 'OSIR-Dashboard-DDS'
    $displayName = 'OSIR Dashboard ROS 2 DDS'
    $creator = '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}'
    $common = @{
        Name = $name
        Direction = 'Inbound'
        Action = 'Allow'
        Protocol = 'UDP'
        LocalPort = $ports
        RemoteAddress = $RobotAddress
    }

    if (Get-NetFirewallRule -Name $name -ErrorAction SilentlyContinue) {
        Set-NetFirewallRule @common -Enabled True -Profile Any
    } else {
        New-NetFirewallRule @common -DisplayName $displayName -Enabled True -Profile Any | Out-Null
    }

    $wslRule = @{
        Name = $name
        Direction = 'Inbound'
        Action = 'Allow'
        Protocol = 'UDP'
        LocalPorts = $ports
        RemoteAddresses = $RobotAddress
        VMCreatorId = $creator
    }
    if (Get-NetFirewallHyperVRule -Name $name -ErrorAction SilentlyContinue) {
        Set-NetFirewallHyperVRule @wslRule -Enabled True
    } else {
        New-NetFirewallHyperVRule @wslRule -DisplayName $displayName -Enabled True | Out-Null
    }
}

function Enable-MirroredNetwork {
    $path = Join-Path $env:USERPROFILE '.wslconfig'
    $original = if (Test-Path -LiteralPath $path) { [IO.File]::ReadAllText($path) } else { '' }
    $section = [regex]::Match($original, '(?im)^[ \t]*\[wsl2\][ \t]*(?:\r?\n|$)(?<body>(?:(?!^[ \t]*\[)[\s\S])*)')
    if ($section.Success) {
        $body = $section.Groups['body']
        if ($body.Value -match '(?im)^[ \t]*networkingMode[ \t]*=') {
            $replacement = $body.Value -replace '(?im)^[ \t]*networkingMode[ \t]*=[^\r\n]*', 'networkingMode=mirrored'
        } else {
            $replacement = "networkingMode=mirrored`r`n" + $body.Value
        }
        $replacement = $replacement -replace '(?im)^[ \t]*guiApplications[ \t]*=[^\r\n]*', 'guiApplications=true'
        $prefix = $original.Substring(0, $body.Index)
        if (!$prefix.EndsWith("`n")) { $prefix += "`r`n" }
        $updated = $prefix + $replacement + $original.Substring($body.Index + $body.Length)
    } else {
        $updated = ($original.TrimEnd() + "`r`n`r`n[wsl2]`r`nnetworkingMode=mirrored`r`n").TrimStart(
            [char[]]"`r`n")
    }
    if ($original -ceq $updated) {
        return $false
    }
    [IO.File]::WriteAllText($path, $updated, $utf8)
    return $true
}

try {
    if ($Stage -eq 'EnableWsl') {
        Invoke-Wsl -Arguments @('--install', '--no-distribution') -AllowedExitCodes @(0, 3010)
        exit 0
    }
    if ($Stage -eq 'UpdateWsl') {
        Invoke-Wsl -Arguments @('--update')
        exit 0
    }
    if ($Stage -eq 'Firewall') {
        Set-DdsFirewall
        exit 0
    }

    if ([Environment]::OSVersion.Version.Build -lt 22621) {
        throw 'Use Windows 11 version 22H2 or newer for WSL mirrored networking.'
    }

    $versionLine = (& $wsl --version | Select-Object -First 1) -replace '\x00', ''
    if ($LASTEXITCODE -ne 0) {
        Invoke-AdministratorStage 'EnableWsl'
        Write-Host 'Restart Windows, then double-click Setup OSIR Dashboard.cmd again.'
        exit 0
    }
    $versionLine = ([string]$versionReport[0]).Replace([string][char]0, '')
    if ($versionLine -match '\d+\.\d+\.\d+(?:\.\d+)?' -and
        [version]$Matches[0] -lt [version]'2.0.9') {
        Invoke-AdministratorStage 'UpdateWsl'
    }

    $distros = ((& $wsl --list --verbose) -join "`n").Replace([string][char]0, '')
    if ($distros -notmatch '(?m)^[ \t]*\*?[ \t]*Ubuntu[ \t]+') {
        Write-Host 'Create your Ubuntu username and password when prompted. Type exit at the Ubuntu prompt to continue setup.'
        Invoke-Wsl -Arguments @('--set-default-version', '2')
        Invoke-Wsl -Arguments @('--install', '--distribution', 'Ubuntu') -AllowedExitCodes @(0, 3010)
        if ($WslExit -eq 3010) {
            Write-Host 'Restart Windows, then double-click Setup OSIR Dashboard.cmd again.'
            exit 0
        }
    } elseif ($distros -match '(?m)^[ \t]*\*?[ \t]*Ubuntu[ \t]+.+[ \t]+1[ \t]*\r?$') {
        Invoke-Wsl -Arguments @('--set-version', 'Ubuntu', '2')
    }

    if (Enable-MirroredNetwork) {
        Write-Host 'Restarting WSL to apply mirrored networking. Running WSL sessions will close.'
        Invoke-Wsl -Arguments @('--shutdown')
    }

    $prefix = @('--distribution', 'Ubuntu', '--cd', $project, '--exec', 'bash', 'docker/setup-dashboard.sh')
    Invoke-Wsl -Arguments ($prefix + '--configure-wsl') -AllowedExitCodes @(0, 42)
    if ($WslExit -eq 42) {
        Invoke-Wsl -Arguments @('--terminate', 'Ubuntu')
    }
    Invoke-Wsl -Arguments ($prefix + '--wsl')

    $envFile = Join-Path $project '.env'
    $envText = if (Test-Path -LiteralPath $envFile) { [IO.File]::ReadAllText($envFile) } else { '' }
    if ($envText -match '(?m)^[ \t]*ROS_DOMAIN_ID[ \t]*=[ \t]*(\d{1,3})[ \t]*(?:#.*)?\r?$') {
        $DomainId = [int]$Matches[1]
    }
    do {
        $answer = (Read-Host "Crawler ROS_DOMAIN_ID [$DomainId]").Trim()
        if (!$answer) { $answer = [string]$DomainId }
        $validDomain = $answer -match '^\d{1,3}$' -and [int]$answer -le 232
    } until ($validDomain)
    $DomainId = [int]$answer
    do {
        $RobotAddress = (Read-Host 'Crawler Ethernet IPv4 address for the firewall rules').Trim()
    } until (Test-RobotAddress $RobotAddress)

    Invoke-AdministratorStage 'Firewall' "-RobotAddress $RobotAddress -DomainId $DomainId"
    $envText = $envText -replace '(?m)^[ \t]*ROS_DOMAIN_ID[ \t]*=[^\r\n]*(\r?\n|$)', ''
    $envText = ($envText.TrimEnd() + "`r`nROS_DOMAIN_ID=$DomainId`r`n").TrimStart([char[]]"`r`n")
    [IO.File]::WriteAllText($envFile, $envText, $utf8)

    # A new WSL session picks up the Docker group assigned by setup.
    Invoke-Wsl -Arguments @('--terminate', 'Ubuntu')
    Invoke-Wsl -Arguments @('--distribution', 'Ubuntu', '--cd', $project, '--exec', 'bash',
        'docker/run-dashboard.sh', '--check-docker')

    $desktop = [Environment]::GetFolderPath('DesktopDirectory')
    $shell = New-Object -ComObject WScript.Shell
    $shortcut = $shell.CreateShortcut((Join-Path $desktop 'OSIR Dashboard.lnk'))
    $shortcut.TargetPath = Join-Path $project 'OSIR Dashboard.cmd'
    $shortcut.WorkingDirectory = $project
    $shortcut.Description = 'Start the OSIR crawler dashboard'
    $shortcut.Save()
    Write-Host 'Setup complete. Open OSIR Dashboard from the desktop.'
} catch {
    Write-Host $_.Exception.Message -ForegroundColor Red
    if ($Stage -ne 'Operator') {
        [void](Read-Host 'Press Enter to close the administrator window')
    }
    exit 1
}
