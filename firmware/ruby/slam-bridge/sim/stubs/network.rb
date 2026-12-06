# frozen_string_literal: true

# espinel's network package: the simulation is already on the host's network
module Network
  class WiFi
    class Auth
      WPA2_AES_PSK = 3
    end

    def self.init(_country = nil) = true
    def self.connect_timeout(_ssid, _password, _auth, _timeout = 60) = true
    def self.ipv4_address = "127.0.0.1"
  end
end
