<#
.SYNOPSIS
StarPilot: for a Windows laptop that runs Jetlink in WSL2. While the comma is
plugged in it keeps the laptop awake with the lid closed, keeps the comma
attached to WSL, and keeps WSL (and the Jetlink service in it) running.

.DESCRIPTION
In WSL2, Windows decides when the laptop sleeps, and usbipd-win carries the
comma's USB into WSL. Three things then drop the link on a drive:
  * closing the lid sleeps the laptop;
  * the comma re-presents its USB gadget (a reboot, a setting change, a
    reconnect), and usbipd does not attach the new one to WSL by itself;
  * WSL shuts its VM down a little after the last Windows window into it
    closes, and jetlink-server with it.
This watches for the comma (USB 1209:0001) every few seconds. While it is
there, and for -GraceMinutes after it leaves, the laptop's lid action is
"do nothing", USB selective suspend is off and Windows is asked not to sleep
on idle. Then everything is put back as it was. It attaches the comma to WSL
whenever usbipd shows it shared but not attached, and keeps one hidden WSL
process running so the VM stays up. An error from usbipd or powercfg goes
to the log, and it keeps watching.

.EXAMPLE
# Once, from PowerShell run as administrator, in this folder:
powershell -ExecutionPolicy Bypass -File .\jetlink-keepawake.ps1 -Install
# Remove it (the lid action is put back):
powershell -ExecutionPolicy Bypass -File .\jetlink-keepawake.ps1 -Uninstall
# Try it in the foreground, without installing:
powershell -ExecutionPolicy Bypass -File .\jetlink-keepawake.ps1 -Watch
#>
[CmdletBinding()]
param(
  [switch]$Install,
  [switch]$Uninstall,
  [switch]$Watch,
  [int]$GraceMinutes = 15,
  [int]$PollSeconds = 3,
  [string]$HardwareId = '1209:0001',
  [string]$Distro = ''
)

# Stop for PowerShell's own errors. Native commands (usbipd, powercfg) go
# through Invoke-Native, never with a stderr redirect of their own: in
# Windows PowerShell 5.1 a redirected stderr line becomes an error record,
# which Stop makes a terminating error.
$ErrorActionPreference = 'Stop'
$TaskName = 'StarPilot Jetlink keep-awake'
$DataDir = Join-Path $env:LOCALAPPDATA 'StarPilot'
$StateFile = Join-Path $DataDir 'jetlink-keepawake.json'
$LogFile = Join-Path $DataDir 'jetlink-keepawake.log'
$InstalledScript = Join-Path $DataDir 'jetlink-keepawake.ps1'

# Power settings by GUID, so a Windows in any language reads the same.
$Settings = @(
  @{ name = 'lid'; sub = '4f971e89-eebd-4455-a8de-9e59040e7347'; setting = '5ca83367-6e45-459f-a27b-476b1d01c936'; hold = 0 },  # lid close action: do nothing
  @{ name = 'usb_suspend'; sub = '2a737441-1930-4402-8d77-b2bebba308a3'; setting = '48e6b7a6-50f5-4782-a5d4-53bb8f07e226'; hold = 0 }  # USB selective suspend: off
)

function Write-Log([string]$Message) {
  $line = '{0:yyyy-MM-dd HH:mm:ss} {1}' -f (Get-Date), $Message
  Write-Host $line
  try {
    if ((Test-Path $LogFile) -and (Get-Item $LogFile).Length -gt 1MB) { Move-Item -Force $LogFile "$LogFile.old" }
    Add-Content -Path $LogFile -Value $line
  } catch { }
}

# Runs a native command and returns its exit code, with its stdout lines in
# $script:NativeOut. usbipd writes its info and warning lines to stderr, and
# in Windows PowerShell 5.1 each stderr line of a native command whose
# stderr is redirected becomes an error record: with ErrorActionPreference
# Stop the first would throw, and end the watcher. So here the preference is
# Continue, stderr is kept as text, and a failure is logged (once, until it
# changes or the command works again) and returned, never thrown.
$script:NativeOut = @()
$script:NativeFailed = @{}
function Invoke-Native([string]$Exe, [string[]]$Arguments) {
  $ErrorActionPreference = 'Continue'
  $code = -1
  $out = @()
  try {
    $out = @(& $Exe @Arguments 2>&1)
    $code = $LASTEXITCODE
  } catch {
    $out = @($_)
  }
  if ($null -eq $code) { $code = -1 }
  $script:NativeOut = @($out | Where-Object { $_ -isnot [System.Management.Automation.ErrorRecord] } | ForEach-Object { "$_" })
  $what = (@($Exe) + @($Arguments)) -join ' '
  if ($code -eq 0) {
    $script:NativeFailed.Remove($what)
  } else {
    $err = @($out | Where-Object { $_ -is [System.Management.Automation.ErrorRecord] } | ForEach-Object { "$_".Trim() } | Where-Object { $_ })
    $line = "$what failed (exit $code): $($err -join ' / ')"
    if ($script:NativeFailed[$what] -ne $line) {
      $script:NativeFailed[$what] = $line
      Write-Log $line
    }
  }
  return $code
}

function Get-PowerIndex($s) {
  if ((Invoke-Native powercfg @('/query', 'SCHEME_CURRENT', $s.sub, $s.setting)) -ne 0) { return $null }
  $out = $script:NativeOut -join "`n"
  # the last two hex values are the current AC and DC settings
  $hex = @([regex]::Matches($out, '0x([0-9a-fA-F]{8})') | ForEach-Object { [Convert]::ToInt64($_.Groups[1].Value, 16) })
  if ($hex.Count -lt 2) { return $null }
  return @{ ac = $hex[$hex.Count - 2]; dc = $hex[$hex.Count - 1] }
}

# True when both values were set.
function Set-PowerIndex($s, [long]$Ac, [long]$Dc) {
  $acCode = Invoke-Native powercfg @('/setacvalueindex', 'SCHEME_CURRENT', $s.sub, $s.setting, "$Ac")
  $dcCode = Invoke-Native powercfg @('/setdcvalueindex', 'SCHEME_CURRENT', $s.sub, $s.setting, "$Dc")
  return ($acCode -eq 0 -and $dcCode -eq 0)
}

Add-Type -Namespace StarPilot -Name Power -MemberDefinition @'
[System.Runtime.InteropServices.DllImport("kernel32.dll")]
public static extern uint SetThreadExecutionState(uint esFlags);
'@
$ES_CONTINUOUS = [uint32]2147483648
$ES_SYSTEM_REQUIRED = [uint32]1

$script:Holding = $false

function Enter-Hold {
  if ($script:Holding) { return }
  $saved = @{}
  foreach ($s in $Settings) {
    $now = Get-PowerIndex $s
    if ($null -ne $now) { $saved[$s.name] = $now }
  }
  # saved before anything changes, so a crash or a reboot still puts them back
  # (the next start does); never over values saved earlier
  if (-not (Test-Path $StateFile)) { $saved | ConvertTo-Json | Set-Content -Path $StateFile }
  foreach ($s in $Settings) {
    if ($saved.ContainsKey($s.name)) { $null = Set-PowerIndex $s $s.hold $s.hold }
  }
  $null = Invoke-Native powercfg @('/setactive', 'SCHEME_CURRENT')
  [StarPilot.Power]::SetThreadExecutionState($ES_CONTINUOUS -bor $ES_SYSTEM_REQUIRED) | Out-Null
  $script:Holding = $true
  Write-Log 'comma connected: lid close does nothing, USB selective suspend off, no idle sleep'
}

function Exit-Hold {
  $restored = $true
  if (Test-Path $StateFile) {
    $saved = $null
    $problem = 'it is empty'
    try {
      $saved = Get-Content -Raw $StateFile | ConvertFrom-Json
    } catch {
      $problem = $_.Exception.Message
    }
    if ($null -eq $saved) {
      # a file cut short by a crash: there is nothing to put back from it
      Write-Log "could not read the saved power settings ($problem); check the lid close action in Power Options"
      Move-Item -Force $StateFile "$StateFile.bad"
    } else {
      foreach ($s in $Settings) {
        $v = $saved.($s.name)
        if ($null -ne $v -and -not (Set-PowerIndex $s ([long]$v.ac) ([long]$v.dc))) { $restored = $false }
      }
      $null = Invoke-Native powercfg @('/setactive', 'SCHEME_CURRENT')
      # a value powercfg did not take stays saved, so the next try has it
      if ($restored) { Remove-Item -Force $StateFile }
    }
  }
  [StarPilot.Power]::SetThreadExecutionState($ES_CONTINUOUS) | Out-Null
  if (-not $restored) {
    Write-Log 'could not put every power setting back (see the powercfg error above); trying again at the next start or when the comma leaves'
  } elseif ($script:Holding) {
    Write-Log "no comma for $GraceMinutes min: power settings put back"
  }
  $script:Holding = $false
}

# The comma's row in `usbipd list`: its bus id and state (Not shared, Shared, Attached).
function Get-Comma {
  if ((Invoke-Native usbipd @('list')) -ne 0) { return $null }
  foreach ($line in $script:NativeOut) {
    if ($line -match '^Persisted') { break }
    if ($line -match ('^\s*(\S+)\s+' + [regex]::Escape($HardwareId) + '\s')) {
      $busid = $Matches[1]
      $state = ($line -split '\s{2,}')[-1].Trim()
      return @{ busid = $busid; state = $state }
    }
  }
  return $null
}

function Connect-Comma($comma) {
  if ($comma.state -like 'Attached*') { return }
  if ($comma.state -like 'Not shared*') {
    if (-not $script:WarnedShare) { Write-Log "the comma ($($comma.busid)) is not shared with WSL: run this script with -Install as administrator once"; $script:WarnedShare = $true }
    return
  }
  if ((Invoke-Native usbipd @('attach', '--wsl', '--busid', $comma.busid)) -eq 0) {
    Write-Log "attached the comma ($($comma.busid)) to WSL"
  }
}

$script:Keeper = $null
function Confirm-WslRunning {
  if ($null -ne $script:Keeper -and -not $script:Keeper.HasExited) { return }
  $wslArgs = @()
  if ($Distro) { $wslArgs += @('-d', $Distro) }
  $wslArgs += @('--exec', 'sleep', 'infinity')
  $script:Keeper = Start-Process -FilePath 'wsl.exe' -ArgumentList $wslArgs -WindowStyle Hidden -PassThru
  Write-Log 'started WSL (keeps the VM, and jetlink-server in it, running)'
}

function Invoke-Watch {
  New-Item -ItemType Directory -Force -Path $DataDir | Out-Null
  if (-not (Get-Command usbipd -ErrorAction SilentlyContinue)) {
    Write-Log 'usbipd-win is not installed: winget install usbipd, then sign in again'
    throw 'usbipd-win is not installed: winget install usbipd'
  }
  # anything a crash left changed goes back first
  try { Exit-Hold } catch { Write-Log "error putting back the power settings, watching anyway: $($_.Exception.Message)" }
  Write-Log "watching for the comma ($HardwareId), grace $GraceMinutes min"
  $lastSeen = [datetime]::MinValue
  $lastError = $null
  try {
    while ($true) {
      # An error in one round (WSL that will not start, a file Windows holds)
      # is logged once and the next round tries again. The watcher does not
      # stop on its own: Task Scheduler would not start it again before the
      # next sign-in.
      try {
        Confirm-WslRunning
        $comma = Get-Comma
        if ($null -ne $comma) {
          $lastSeen = Get-Date
          # the comma first: a hold that cannot be saved must not keep it off WSL
          Connect-Comma $comma
          Enter-Hold
        } elseif ($script:Holding -and ((Get-Date) - $lastSeen).TotalMinutes -ge $GraceMinutes) {
          Exit-Hold
        }
        $lastError = $null
      } catch {
        $message = "$($_.Exception.Message)"
        if ($message -ne $lastError) { Write-Log "error, trying again: $message" }
        $lastError = $message
      }
      Start-Sleep -Seconds $PollSeconds
    }
  } finally {
    Exit-Hold
  }
}

function Test-Admin {
  $id = [Security.Principal.WindowsIdentity]::GetCurrent()
  return (New-Object Security.Principal.WindowsPrincipal($id)).IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
}

if ($Install) {
  if (-not (Test-Admin)) { throw 'Run -Install from PowerShell started as administrator.' }
  if (-not (Get-Command usbipd -ErrorAction SilentlyContinue)) { throw 'Install usbipd-win first: winget install usbipd' }
  New-Item -ItemType Directory -Force -Path $DataDir | Out-Null
  Copy-Item -Force $PSCommandPath $InstalledScript
  # Share the comma with WSL by its USB id, whichever port it is on (usbipd 4.2+);
  # older versions have no policy command, and share it by port when it is
  # plugged in now.
  if ((Invoke-Native usbipd @('policy', 'add', '--effect', 'Allow', '--operation', 'AutoBind', '--hardware-id', $HardwareId)) -eq 0) {
    Write-Log "usbipd shares the comma ($HardwareId) with WSL on any port"
  } else {
    $comma = Get-Comma
    if ($null -eq $comma) {
      Write-Log 'plug the comma in and run -Install again so usbipd can share it with WSL'
    } elseif ((Invoke-Native usbipd @('bind', '--busid', $comma.busid)) -eq 0) {
      Write-Log "shared the comma ($($comma.busid)) with WSL"
    }
  }
  $user = "$env:USERDOMAIN\$env:USERNAME"
  $argLine = "-NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File `"$InstalledScript`" -Watch -GraceMinutes $GraceMinutes"
  if ($Distro) { $argLine += " -Distro `"$Distro`"" }
  $action = New-ScheduledTaskAction -Execute 'powershell.exe' -Argument $argLine
  $trigger = New-ScheduledTaskTrigger -AtLogOn -User $user
  $principal = New-ScheduledTaskPrincipal -UserId $user -LogonType Interactive -RunLevel Limited
  # Restart on failure covers a start that fails (Task Scheduler could not
  # launch it); it does not start the script again if the script exits,
  # whatever its exit code. So once it watches, the script does not stop on
  # an error (Invoke-Watch). No time limit: the default stops it after 3 days.
  $settings = New-ScheduledTaskSettingsSet -AllowStartIfOnBatteries -DontStopIfGoingOnBatteries -ExecutionTimeLimit ([TimeSpan]::Zero) `
    -RestartCount 999 -RestartInterval (New-TimeSpan -Minutes 1) -MultipleInstances IgnoreNew
  # an older copy still running would ignore the new start (IgnoreNew)
  Stop-ScheduledTask -TaskName $TaskName -ErrorAction SilentlyContinue
  Register-ScheduledTask -TaskName $TaskName -Action $action -Trigger $trigger -Principal $principal -Settings $settings -Force | Out-Null
  Start-ScheduledTask -TaskName $TaskName
  Write-Log "installed: '$TaskName' runs at every sign-in. Log: $LogFile"
} elseif ($Uninstall) {
  Stop-ScheduledTask -TaskName $TaskName -ErrorAction SilentlyContinue
  Unregister-ScheduledTask -TaskName $TaskName -Confirm:$false -ErrorAction SilentlyContinue
  Exit-Hold
  Remove-Item -Force -ErrorAction SilentlyContinue $InstalledScript
  if ((Test-Path $StateFile) -or (Test-Path "$StateFile.bad")) {
    Write-Log 'removed; check the lid close action and USB selective suspend in Power Options, which could not all be put back'
  } else {
    Write-Log 'removed; power settings are as they were'
  }
} elseif ($Watch) {
  Invoke-Watch
} else {
  Get-Help $PSCommandPath -Detailed
}
