param(
    [Parameter(Mandatory=$true)][string]$LogPath,
    [Parameter(Mandatory=$true)][string]$StopFile,
    [int]$MaxMinutes=75
)
# Temporary sleep inhibition only; no power plan or display settings change.
Add-Type -AssemblyName System.Windows.Forms
Add-Type -TypeDefinition @'
using System.Runtime.InteropServices;
public static class AcBenchmarkPower {
    [DllImport("kernel32.dll", SetLastError = true)]
    public static extern uint SetThreadExecutionState(uint flags);
}
'@
$limit=(Get-Date).AddMinutes($MaxMinutes)
try {
    if([AcBenchmarkPower]::SetThreadExecutionState(2147483649) -eq 0){throw 'Unable to prevent system sleep'}
    while((Get-Date) -lt $limit -and -not (Test-Path -LiteralPath $StopFile)) {
        $status=[System.Windows.Forms.SystemInformation]::PowerStatus
        $record=[pscustomobject]@{
            utc=(Get-Date).ToUniversalTime().ToString('o')
            power=$status.PowerLineStatus.ToString()
            battery_fraction=$status.BatteryLifePercent
        }
        [System.IO.File]::AppendAllText($LogPath, ($record | ConvertTo-Json -Compress)+[Environment]::NewLine)
        Start-Sleep -Seconds 5
    }
} finally {
    [void][AcBenchmarkPower]::SetThreadExecutionState(2147483648)
}
