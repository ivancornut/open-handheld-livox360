# Lets Windows reach a Livox lidar plugged into an Ethernet port, even when the
# Wi-Fi uses the same 192.168.1.x range. Run as administrator.
#   Apply: powershell -ExecutionPolicy Bypass -File setup_network_windows.ps1
#   Undo : powershell -ExecutionPolicy Bypass -File setup_network_windows.ps1 -Undo
param(
  [string]$Interface = 'Ethernet 2',
  [string]$HostIp    = '192.168.1.50',
  [string]$LidarIp   = '192.168.1.196',
  [switch]$Undo
)
$ErrorActionPreference = 'Stop'
$rule = 'Livox lidar UDP (Lidar_software)'

# Remove anything left by a previous run, so the script can be repeated safely.
Get-NetFirewallRule -DisplayName $rule -ErrorAction SilentlyContinue | Remove-NetFirewallRule
Get-NetRoute -DestinationPrefix "$LidarIp/32" -InterfaceAlias $Interface -ErrorAction SilentlyContinue |
  Remove-NetRoute -Confirm:$false
Get-NetIPAddress -IPAddress $HostIp -InterfaceAlias $Interface -ErrorAction SilentlyContinue |
  Remove-NetIPAddress -Confirm:$false

if ($Undo) {
  Set-NetIPInterface -InterfaceAlias $Interface -AddressFamily IPv4 -Dhcp Enabled
  "Undone: '$Interface' is back to automatic addressing (DHCP)."
  exit 0
}

# /32 keeps the rest of 192.168.1.x on the Wi-Fi; only the lidar goes through Ethernet.
Set-NetIPInterface -InterfaceAlias $Interface -AddressFamily IPv4 -Dhcp Disabled
New-NetIPAddress -InterfaceAlias $Interface -IPAddress $HostIp -PrefixLength 32 | Out-Null
New-NetRoute -InterfaceAlias $Interface -DestinationPrefix "$LidarIp/32" -NextHop 0.0.0.0 | Out-Null
New-NetFirewallRule -DisplayName $rule -Direction Inbound -Action Allow -Protocol UDP `
  -LocalPort 56101,56201,56301,56401 -RemoteAddress $LidarIp -Profile Any | Out-Null
"Done: $LidarIp is reachable through '$Interface' ($HostIp)."
