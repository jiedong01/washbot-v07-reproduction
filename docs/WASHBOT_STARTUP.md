# WashBot product-layer service profile

The `safe_product_layer` service profile below targets the earlier `install` overlay. The deployed debug environment uses `install_v2` and `src/washbot_debug_control/scripts/debug-v2`. See the [workspace README](../README.md).

The product-layer service was designed with the following lifecycle:

```text
washbot.service
  -> scripts/start_washbot.sh
  -> washbot_product_layer.launch.py
  -> product-layer nodes + washbot_api
```

The current `safe_product_layer` profile intentionally starts only the product
layer and API with `plan_only:=true`. It does not start the base driver, motion
chain, MCU communication, Nav2 servers, or final motion output. An unsupported
profile fails closed. A future motion-capable whole-robot profile must be added
only after its safety and motion-admission review; it must preserve the
`enable_final_output`, motion-gate, and task-admission defaults.

The historical unit targets `/etc/systemd/system/washbot.service`. In that profile the product launch owns `washbot_api`.

The API node is stateless. Its launch definition uses a three-second respawn
delay, so an API-only crash rebuilds its state cache and mDNS registration
without changing safety state or issuing a product command. The system service
uses `Restart=on-failure` for failure of the top-level ROS launch process.

The deployed RDK can retain static addresses on maintenance Ethernet/USB
interfaces. Install `deploy/avahi/avahi-daemon.conf` as
`/etc/avahi/avahi-daemon.conf`. Its `use-iff-running=yes` ignores inactive
interfaces, while `publish-addresses=no` prevents the system daemon from
publishing a competing, host-wide `washbot.local` address set. The API owns
that hostname's A record and binds Zeroconf to the lowest-metric default-route
address. This does not hard-code `wlan0`: a future default route through
Ethernet remains eligible for mDNS.
