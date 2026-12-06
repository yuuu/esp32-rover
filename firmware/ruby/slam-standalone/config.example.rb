# Copy this file to config.rb (git ignores it) and fill in the Wi-Fi settings.

# :ap  - the rover is an access point of its own: join AP_SSID from the host,
#        and the rover is at 192.168.4.1 (no router needed)
# :sta - the rover joins your network, WIFI_SSID (its address comes from the router's DHCP)
WIFI_MODE = :ap

# :ap
AP_SSID = "esp32-rover"
AP_PASSWORD = "change-me-please" # 8 to 63 characters (WPA2)
AP_CHANNEL = 6                   # 1 to 13

# :sta
WIFI_SSID = "my-ssid"
WIFI_PASSWORD = "my-password"
