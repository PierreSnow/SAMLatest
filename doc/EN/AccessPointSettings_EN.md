# Configure the wireless access point

## Principle

Each prototype embeds a RPi board whose system is configured to automatically generate an access point, that is to say: a wireless local access network to which other devices can connect. This configuration is included in the settings defined in the generic disk image deployed on every new prototype. Thanks to this access point, a remote computer can communicate with the program SAM running on a prototype, for instance in order to use the menu-based interface through a SSH connection, monitor EMG signals with the Web interface on a browser, or transmit motion tracking data from an Optitrack setup to the program.

Generating the access point relies on two software utilities running in the background (as "daemons"):

  * HostAPD (`hostapd`)
  * DNSMasq (`dnsmasq`)

## Network settings

The wireless network's settings are defined in the file `/etc/hostapd/hostapd.conf`. The default settings are as followed:

```bash
country_code=FR
interface=wlan0
ssid=sam_XX:XX:XX:XX:XX:XX
hw_mode=g
channel=7
macaddr_acl=0
auth_algs=1
ignore_broadcast_ssid=0
wpa=2
wpa_passphrase=ISIR@xflr6
wpa_key_mgmt=WPA-PSK
wpa_pairwise=TKIP
rsn_pairwise=CCMP
```

The setting `interface` defines which network card to use when generating the access point. On the RPi board, there is only one network card available, so this setting's value is always `wlan0`.

### Authentication method

  * `auth_algs`
  * `wpa`
  * `wpa_key_mgmt`
  * `wpa_pairwise`
  * `rsn_pairwise`

It is recommended not to modify these settings' default values, which define WPA2 as the authentication method to connect to the access point.

  * `macaddr_acl` defines whether or not to activate access restriction based on MAC addresses (`0`‌ : allowed unless blacklisted, `1` : forbidden unless whitlisted)
  * `ignore_broadcast_ssid` defines whether or not the network's name is visible. Keep its value at `0`!

### Connection credentials

  * `ssid` defines the access point's name, which appears in the list of wireless networks detected by a remote device. The value must be between quotes `"` if it containes spaces.
  * `wpa_passphrase` defines the password required to connect to the network, and must be **at least eight characters long**.

Modifying the network's SSID can be useful if you want to distinguish it from other prototypes' access points more easily than from MAC addresses. Obviously, after changing the SSID or password, the credentials saved on devices that connect automatically to the access point should be updated accordingly.

### Channels and frequency bands

  * `hw_mode` defines the wireless emission mode
    * Its value, as a single letter, refers to the corresponding amendment of the IEEE 802.11 norm.
    * In practice, this setting determines the frequency band on which the RPi board will emit.
    * Possible values for the RPi board model 3B+ are `g` (2.4GHz band) and `a` (5GHz) band.
  * `channel` defines the channel, that is to say: the frequency range that the signal will occupy
    * This range is typically 20MHz-wide
    * The channels in the 2.4GHz band are numbered from 1 to 14, but only values from 6 to 11 should be valid for this model of RPi.
    * Those in the 5GHz band are not numbered continuously, starting from 36 (see this [list of channels](https://en.wikipedia.org/wiki/List_of_WLAN_channels#5_GHz_(802.11a/h/n/ac/ax))).

For advanced configuration, other settings such as `beacon_interval` or `dtim_period` are available but not required in most cases.

## Address settings

The settings related to IP addressing are defined in the file `/etc/dnsmasq.conf`. The default settings are as followed:

```
interface=wlan0
dhcp-range=10.0.0.10,10.0.0.100,255.255.255.0,24h
domain=wlan
address=/sam.wlan/10.0.0.1
```

  * Similarly as previously, `interface` keeps its value `wlan0`.
  * `dhcp-range` defines the range where IP addresses are allocated for devices connected to the access point.
    * `10.0.0.10` is the range's start.
    * `10.0.0.100` is the end.
    * `255.255.255.0` is the sub-network mask, forcing address to differ only in the last byte.
    * `24h` is the "lease"'s duration, for which a device keeps the same address.
  * `address` defines the RPi board's own IP address.

