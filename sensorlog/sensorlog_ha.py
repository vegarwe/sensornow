#!/usr/bin/env python3
"""Surface the newest sample of each ESP-NOW frame in Home Assistant.

Runs inside the sensorlog service, after the frame has been archived. For each
frame it publishes the *last* sample in the burst -- the one the sensor took
immediately before transmitting -- and nothing else.

The buffered samples are deliberately dropped here. Home Assistant stamps every
state with the moment it arrives and offers no way to backdate one, so replaying
the older samples would record ten readings at the same second: worse than not
having them. The real history is the archive, which keeps all of them with their
computed timestamps, and sensorlog_parse.py reads it.

Discovery is lazy and per measurement
-------------------------------------
An entity is announced the first time a device sends a *valid* value for it, so
nothing here needs a list of which board has which sensor:

  - c4:dd:57:8c:e8:20 sends batt:0 (no divider fitted), so it gets no battery
    entity -- rather than one reading a permanent 0V.
  - c8:2b:96:b5:90:e0 sends humidity 1.00 (dead sensor), so it gets no humidity
    entity. Fit a working sensor and the entity appears by itself, no redeploy.

If a measurement was valid before and goes bad, nothing is published for it and
expire_after takes the entity unavailable. Both directions self-healing.

One topic per measurement
-------------------------
Each reading gets its own topic carrying a bare number, rather than one JSON
object per device picked apart with value_template. That is what makes "publish
nothing for a measurement" mean exactly one thing: a frame with a dead humidity
sensor simply does not write to the humidity topic, so that entity holds its
last value and then expires. Sharing one payload would instead leave the
template resolving an undefined key, whose result depends on the Home Assistant
version rather than on anything decided here.

It also means no Jinja at all, and `mosquitto_sub -t 'sensorlog/#' -v` prints
something readable.

Staleness
---------
A healthy sensor only transmits once its buffer is full or the temperature has
moved more than 1C, so with sleep_s=300 and a 10-deep buffer it can legitimately
stay quiet for 50 minutes. expire_after has to sit above that, or every sensor
would spend most of its life "unavailable"; it also has to sit below infinity, or
a flat battery would show the last temperature it ever read, forever.
"""

import json

from sensorlog_parse import (
    MAX_BUFFERED,
    battery_volts,
    parse_payload,
    usable_humidity,
    usable_temperature,
)

# expire_after = EXPIRE_FACTOR * MAX_BUFFERED * interval_s. At 1.5 that leaves
# room for a full 10-deep batch plus a handful of lost ESP-NOW sends (a failed
# delivery costs one interval, not a whole batch -- the firmware resets
# reading_count right after esp_now_send regardless of the result).
EXPIRE_FACTOR = 1.5

# Friendly names, by MAC. Anything not listed falls back to the MAC itself, and
# can also just be renamed in the Home Assistant UI -- unique_id is what ties
# an entity to its history, and that never contains the name.
DEVICE_NAMES = {
    "c4:dd:57:8c:e8:20": "Ambulerende",  # the movable one; PPK2 bench board
    "c4:dd:57:8c:fd:a4": "18650",        # runs off an 18650 cell
    "c8:2b:96:b5:90:e0": "Kjeller",      # basement; ESP32-01 with a divider
}

# One entry per thing we can publish. The key is both the field in the state
# payload and the last segment of the discovery topic.
MEASUREMENTS = {
    "temperature": {
        "name": "Temperature",
        "device_class": "temperature",
        "unit_of_measurement": "°C",
        "suggested_display_precision": 1,
    },
    "humidity": {
        "name": "Humidity",
        "device_class": "humidity",
        "unit_of_measurement": "%",
        "suggested_display_precision": 0,
    },
    "voltage": {
        "name": "Battery voltage",
        "device_class": "voltage",
        "unit_of_measurement": "V",
        "suggested_display_precision": 2,
        # Not device_class battery: that one means percent, and a voltage ->
        # percent curve for a li-ion cell is mostly invention.
        "entity_category": "diagnostic",
    },
}


def slug(mac):
    """MAC -> something legal in a discovery topic and an entity id."""
    return mac.replace(":", "_").replace("-", "_").lower()


class HomeAssistant:
    def __init__(self, client, prefix="homeassistant", state_prefix="sensorlog", log=print):
        self.client = client
        self.prefix = prefix.rstrip("/")
        self.state_prefix = state_prefix.rstrip("/")
        self.log = log
        # (mac, measurement) -> the config payload last published for it. Keyed
        # by content so a changed expire_after or name is re-announced, and an
        # unchanged one costs nothing.
        self.announced = {}

    def reset(self):
        """Forget what has been announced. Called on every (re)connect.

        The configs are retained, so the broker still has them -- but if it was
        restarted without persistence they are gone, and re-announcing a few
        of them per reconnect is cheaper than finding out which.
        """
        self.announced.clear()

    def handle(self, received, topic, payload_text):
        """One raw message, already archived. -> True if anything was published."""
        frame = parse_payload(received, topic, payload_text)
        if frame is None or not frame.mac or not frame.samples:
            return False

        # The last sample is the one taken just before transmitting; the rest
        # are history and belong to the archive, not to HA.
        latest = frame.samples[-1]
        values = {
            "temperature": usable_temperature(latest.temperature),
            "humidity": usable_humidity(latest.humidity),
            "voltage": battery_volts(frame.mac, frame.battery_raw, frame.battery_key),
        }
        values = {key: value for key, value in values.items() if value is not None}
        if not values:
            return False

        expire_after = int(EXPIRE_FACTOR * MAX_BUFFERED * frame.interval_s)
        for measurement in values:
            self._announce(frame.mac, measurement, expire_after)

        # All published non-retained, on purpose. A retained state is
        # redelivered on reconnect with no indication of its age, so
        # expire_after would treat a reading from last week as current --
        # exactly the stale-value-shown-as-live that expire_after exists to
        # prevent. The cost is up to one sleep interval of "unavailable" after
        # a Home Assistant restart.
        self._publish(
            self.attributes_topic(frame.mac),
            {"interval_s": frame.interval_s, "samples": len(frame.samples)},
            retain=False,
        )
        for measurement, value in values.items():
            self._publish(self.state_topic(frame.mac, measurement), value, retain=False)
        return True

    def state_topic(self, mac, measurement):
        # The MAC is kept verbatim, colons and all, so this lines up with the
        # now/<mac> it came from and stays greppable from mosquitto_sub.
        return f"{self.state_prefix}/{mac}/{measurement}"

    def attributes_topic(self, mac):
        return f"{self.state_prefix}/{mac}/attributes"

    def _announce(self, mac, measurement, expire_after):
        config = self._config(mac, measurement, expire_after)
        key = (mac, measurement)
        if self.announced.get(key) == config:
            return
        # node_id carries the service name, as tempgw's and afs-bridge's do on
        # this broker: it makes ownership of a discovery topic obvious, and it
        # means two publishers can never collide over one sensor.
        topic = f"{self.prefix}/sensor/sensorlog_{slug(mac)}/{measurement}/config"
        # Retained: an entity has to survive a Home Assistant restart without
        # waiting for the sensor to wake up and say it exists again.
        if self._publish(topic, config, retain=True):
            self.announced[key] = config
            self.log(f"sensorlog: announced {mac} {measurement} (expire_after {expire_after}s)")

    def _config(self, mac, measurement, expire_after):
        spec = MEASUREMENTS[measurement]
        config = {
            # Bare number, no value_template -- see the module docstring.
            "state_topic": self.state_topic(mac, measurement),
            "json_attributes_topic": self.attributes_topic(mac),
            "state_class": "measurement",
            "expire_after": expire_after,
            # has_entity_name + a per-measurement name lets HA compose the
            # friendly name from the device, so renaming the device in the UI
            # renames all of its entities.
            "has_entity_name": True,
            "unique_id": f"sensorlog_{slug(mac)}_{measurement}",
            "object_id": f"sensorlog_{slug(mac)}_{measurement}",
            "device": {
                "identifiers": [f"sensorlog_{slug(mac)}"],
                "connections": [["mac", mac]],
                "name": DEVICE_NAMES.get(mac, mac),
                "manufacturer": "sensor_now",
            },
        }
        config.update(spec)
        return config

    def _publish(self, topic, payload, retain):
        # Numbers go out bare; dicts as JSON. json.dumps does both, and in
        # particular renders a float without Python's repr surprises.
        info = self.client.publish(topic, json.dumps(payload), qos=1, retain=retain)
        if info.rc != 0:
            # Almost always "not connected": paho queues nothing at qos 1 while
            # offline. Say which topic was lost and carry on -- the next frame
            # republishes the state, and reset() re-announces the config.
            self.log(f"sensorlog: publish to {topic} failed: rc {info.rc}")
            return False
        return True
