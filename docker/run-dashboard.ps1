$ErrorActionPreference = 'Stop'

Add-Type -TypeDefinition @'
using System;
using System.Globalization;
using System.Runtime.InteropServices;

public static class DashboardController
{
    [StructLayout(LayoutKind.Sequential)]
    private struct State
    {
        public uint Packet;
        public ushort Buttons;
        public byte LeftTrigger, RightTrigger;
        public short LeftX, LeftY, RightX, RightY;
    }

    [DllImport("xinput1_4.dll")]
    private static extern uint XInputGetState(uint index, out State state);

    public static string Read()
    {
        State gamepad = new State();
        int connected = 0;
        for (uint index = 0; index < 4; index++)
        {
            State state;
            if (XInputGetState(index, out state) == 0)
            {
                gamepad = state;
                connected++;
            }
        }

        // Require a single XInput device so a second controller cannot take over.
        if (connected != 1)
            return "offline";

        // XInput to Linux xbox gamepad button ordering used by crawler teleop.
        int[] masks = { 0x1000, 0x2000, 0x4000, 0x8000, 0x0100, 0x0200, 0x0020, 0x0010 };
        int buttons = 0;
        for (int i = 0; i < masks.Length; i++)
            if ((gamepad.Buttons & masks[i]) != 0)
                buttons |= 1 << i;

        return String.Format(CultureInfo.InvariantCulture, "{0} {1} {2} {3} {4}",
            DateTimeOffset.UtcNow.ToUnixTimeMilliseconds(),
            Math.Min(32767, -(int)gamepad.LeftX), gamepad.LeftY,
            Math.Min(32767, -(int)gamepad.RightX), buttons);
    }
}
'@

$info = New-Object System.Diagnostics.ProcessStartInfo
$info.FileName = "$env:WINDIR\System32\wsl.exe"
$info.WorkingDirectory = Split-Path -Parent $PSScriptRoot
$info.Arguments = '--distribution Ubuntu --cd "{0}" --exec bash docker/run-dashboard.sh windows' -f $info.WorkingDirectory
$info.UseShellExecute = $false
$info.RedirectStandardInput = $true
$dashboard = [System.Diagnostics.Process]::Start($info)
try {
    while (!$dashboard.HasExited) {
        try {
            $dashboard.StandardInput.WriteLine([DashboardController]::Read())
            $dashboard.StandardInput.Flush()
        } catch [System.IO.IOException] {
            break
        }
        Start-Sleep -Milliseconds 50
    }
} finally {
    $dashboard.StandardInput.Close()
    if (!$dashboard.WaitForExit(5000)) {
        $dashboard.Kill()
    }
}
exit $dashboard.ExitCode
