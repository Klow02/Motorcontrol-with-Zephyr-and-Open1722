#!/bin/sh
## @file setup_access_point.sh
## @brief Turns the Raspberry Pi into a WLAN access point (one-time setup).
##
## @details
## Run ONCE on the Pi:   sudo sh setup_access_point.sh
##
## Requirement: Raspberry Pi OS "Bookworm" or newer (uses NetworkManager / nmcli).
## Result:
##   - The Pi creates the WLAN "MotorRegelung" (IP address of the Pi: 192.168.4.1)
##   - ESP1 and ESP2 connect to it (fixed IPs .51 and .52, set in the ESP firmware)
##   - A phone / laptop also joins this WLAN and opens in the browser:
##       http://192.168.4.1:8080      (the dashboard, see dashboard.py)
##   - The WLAN is started automatically at every boot (connection.autoconnect).
##
## @note SSID and password MUST match common/projekt_config.h
##       (WIFI_SSID / WIFI_PASSWORT) of the ESP firmware.
## @warning Afterwards the Pi's wlan0 is NO LONGER connected to your home
##          network.  Access to the Pi is then possible via the cable (eth0)
##          or via the new WLAN.
##
## Undo:   sudo nmcli connection delete MotorAP
##
## Walk-through of the script:
##   1. set -e              : stop at the first failing command
##   2. root check          : nmcli connection changes need root rights
##   3. rfkill unblock wifi : the radio may be soft-blocked until a country is set
##   4. nmcli connection delete : remove an older MotorAP profile (makes the
##                            script safe to run repeatedly)
##   5. nmcli connection add: create the access-point profile (details below)
##   6. nmcli connection up : start the access point right now
set -e

## SSID (network name) of the access point
SSID="MotorRegelung"
## WPA2 password, at least 8 characters
PASSWORT="motor12345"        # at least 8 characters
## 2.4 GHz channel (1, 6 or 11 are usually the best choice)
KANAL=6                      # 2.4 GHz channel (1, 6 or 11 are usually best)
## Address of the Pi in the access-point network (with /24 netmask)
PI_IP="192.168.4.1/24"

if [ "$(id -u)" -ne 0 ]; then
    echo "Bitte mit sudo ausfuehren: sudo sh $0"
    exit 1
fi

# Unblock the WLAN radio (in case it is blocked by the country setting)
rfkill unblock wifi || true

# Remove an old version of this connection, if present
nmcli connection delete MotorAP >/dev/null 2>&1 || true

# Create the access point.
#   type wifi / ifname wlan0 / con-name MotorAP : a WLAN profile on interface wlan0
#   ssid                                         : network name
#   802-11-wireless.mode ap                      : act as access point (not as client)
#   802-11-wireless.band bg / .channel           : 2.4 GHz band, fixed channel
#   wifi-sec.key-mgmt wpa-psk / wifi-sec.psk     : WPA2 with pre-shared key (password)
#   wifi-sec.proto rsn, pairwise ccmp, group ccmp: force pure WPA2-AES; the ESP32
#                                                  rejected mixed modes (disconnect reason 211)
#   ipv4.method shared / ipv4.addresses          : fixed Pi address and an automatic
#                                                  DHCP server for phone/laptop
#                                                  (the ESPs use fixed IPs)
#   ipv6.method disabled                         : IPv6 is not needed
#   connection.autoconnect yes / -priority 100   : start automatically at boot,
#                                                  with priority over other profiles
nmcli connection add type wifi ifname wlan0 con-name MotorAP ssid "$SSID" \
    802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel "$KANAL" \
    wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASSWORT" \
    wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp \
    ipv4.method shared ipv4.addresses "$PI_IP" \
    ipv6.method disabled \
    connection.autoconnect yes connection.autoconnect-priority 100

nmcli connection up MotorAP

echo
echo "Fertig. WLAN '$SSID' ist aktiv, Pi-Adresse 192.168.4.1"
echo "Dashboard starten:  python3 dashboard.py   ->  http://192.168.4.1:8080"
echo "Rueckgaengig machen: sudo nmcli connection delete MotorAP"
