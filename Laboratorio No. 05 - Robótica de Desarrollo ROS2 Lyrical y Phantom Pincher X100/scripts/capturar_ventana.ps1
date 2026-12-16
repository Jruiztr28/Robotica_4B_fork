# =============================================================================
# capturar_ventana.ps1 - Laboratorio 05
# Trae al frente la primera ventana visible cuyo titulo contenga -Title y
# guarda una captura PNG de esa ventana en -Out (tambien se puede buscar por
# clase con -Class). Si no la encuentra NO captura nada (para no guardar por
# error otras ventanas del escritorio). Lo llama scripts/capturar_rviz.sh.
# =============================================================================
param(
    [string]$Title = '',
    [string]$Class = '',
    [Parameter(Mandatory = $true)][string]$Out,
    [switch]$Maximize
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing
Add-Type -AssemblyName System.Windows.Forms
Add-Type -TypeDefinition @"
using System;
using System.Text;
using System.Runtime.InteropServices;
public static class Lab5Win {
    public delegate bool EnumProc(IntPtr hWnd, IntPtr lParam);
    [DllImport("user32.dll")] public static extern bool EnumWindows(EnumProc cb, IntPtr lParam);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)] public static extern int GetWindowText(IntPtr hWnd, StringBuilder sb, int max);
    [DllImport("user32.dll", CharSet = CharSet.Unicode)] public static extern int GetClassName(IntPtr hWnd, StringBuilder sb, int max);
    [DllImport("user32.dll")] public static extern bool IsWindowVisible(IntPtr hWnd);
    [DllImport("user32.dll")] public static extern bool IsIconic(IntPtr hWnd);
    [DllImport("user32.dll")] public static extern bool ShowWindow(IntPtr hWnd, int cmd);
    [DllImport("user32.dll")] public static extern bool SetForegroundWindow(IntPtr hWnd);
    [DllImport("user32.dll")] public static extern bool BringWindowToTop(IntPtr hWnd);
    [DllImport("user32.dll")] public static extern void keybd_event(byte vk, byte scan, uint flags, UIntPtr extra);
    [DllImport("user32.dll")] public static extern bool SetProcessDPIAware();
    [DllImport("user32.dll")] public static extern bool GetWindowRect(IntPtr hWnd, out RECT r);
    [DllImport("dwmapi.dll")] public static extern int DwmGetWindowAttribute(IntPtr hWnd, int attr, out RECT r, int size);
    [StructLayout(LayoutKind.Sequential)] public struct RECT { public int Left, Top, Right, Bottom; }

    public static IntPtr Find(string pattern, string cls) {
        IntPtr found = IntPtr.Zero;
        EnumWindows(delegate (IntPtr h, IntPtr l) {
            if (!IsWindowVisible(h)) return true;
            StringBuilder sb = new StringBuilder(512);
            GetWindowText(h, sb, 512);
            string t = sb.ToString();
            StringBuilder cb = new StringBuilder(256);
            GetClassName(h, cb, 256);
            bool okTitle = pattern.Length == 0 || (t.Length > 0 && t.IndexOf(pattern, StringComparison.OrdinalIgnoreCase) >= 0);
            bool okClass = cls.Length == 0 || cb.ToString() == cls;
            if (okTitle && okClass) {
                found = h;
                return false;
            }
            return true;
        }, IntPtr.Zero);
        return found;
    }

    public static RECT Bounds(IntPtr h) {
        RECT r;
        if (DwmGetWindowAttribute(h, 9, out r, Marshal.SizeOf(typeof(RECT))) != 0) {
            GetWindowRect(h, out r);
        }
        return r;
    }
}
"@

[void][Lab5Win]::SetProcessDPIAware()
if ($Title -eq '' -and $Class -eq '') { throw 'Indique -Title o -Class' }
$h = [Lab5Win]::Find($Title, $Class)

if ($h -eq [IntPtr]::Zero) {
    Write-Output "NO_ENCONTRADA: no hay ventana con titulo '$Title' / clase '$Class'"
    exit 2
} else {
    if ([Lab5Win]::IsIconic($h)) { [void][Lab5Win]::ShowWindow($h, 9) }
    if ($Maximize) { [void][Lab5Win]::ShowWindow($h, 3); Start-Sleep -Milliseconds 1500 }
    # Pulsar y soltar ALT permite que SetForegroundWindow funcione desde un script.
    [Lab5Win]::keybd_event(0x12, 0, 0, [UIntPtr]::Zero)
    [Lab5Win]::keybd_event(0x12, 0, 2, [UIntPtr]::Zero)
    [void][Lab5Win]::BringWindowToTop($h)
    [void][Lab5Win]::SetForegroundWindow($h)
    Start-Sleep -Milliseconds 700
    $r = [Lab5Win]::Bounds($h)
    $x = $r.Left; $y = $r.Top; $w = $r.Right - $r.Left; $hh = $r.Bottom - $r.Top
    $modo = "ventana '$Title$Class'"
}

if ($w -le 0 -or $hh -le 0) { throw "Tamano de captura invalido ($w x $hh)" }
$bmp = New-Object System.Drawing.Bitmap $w, $hh
$g = [System.Drawing.Graphics]::FromImage($bmp)
$g.CopyFromScreen($x, $y, 0, 0, $bmp.Size)
$g.Dispose()
$dir = Split-Path -Parent $Out
if ($dir -and -not (Test-Path $dir)) { New-Item -ItemType Directory -Path $dir | Out-Null }
$bmp.Save($Out, [System.Drawing.Imaging.ImageFormat]::Png)
$bmp.Dispose()
Write-Output "OK $modo -> $Out ($w x $hh)"
