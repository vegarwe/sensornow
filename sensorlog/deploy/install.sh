#!/bin/sh
# Deploy sensorlog on murverket: pull, fix ownership, restart. Idempotent.
#   ssh root@murverket.hfgt47 /opt/sensor_now/sensorlog/deploy/install.sh
#
# Run as root. Also the way to set the box up from scratch after the first
# clone: it creates the service user and the secret file if they are missing.
#
# It deliberately does NOT touch /var/lib/sensorlog. That is years of data, and
# a deploy script has no business writing there.
set -e

REPO=/opt/sensor_now
SECRET=/etc/sensorlog/mqtt.passwd
CACERT=/etc/sensorlog/ca.crt
BROKER_CA=/etc/mosquitto/certs/ca.crt

cd "$REPO"

if [ -d .git ]; then
    git pull --ff-only
fi

# Service user: no login, no home, nothing but the right to run python and
# write its StateDirectory.
if ! id sensorlog >/dev/null 2>&1; then
    echo "creating sensorlog system user"
    useradd --system --no-create-home --home-dir /nonexistent --shell /usr/sbin/nologin sensorlog
fi

if [ ! -s "$SECRET" ]; then
    echo "MISSING $SECRET -- create it and add the matching broker user:"
    echo "  install -d -m 700 /etc/sensorlog"
    echo "  openssl rand -hex 24 > $SECRET && chmod 600 $SECRET"
    echo "  mosquitto_passwd -b /etc/mosquitto/passwd sensorlog \"\$(cat $SECRET)\""
    echo "  # then 'topic read now/#' for user sensorlog in /etc/mosquitto/aclfile"
    exit 1
fi

# The service reaches the CA through LoadCredential, so it only has to be
# readable by root here -- see the comment in sensorlog.service for why we do
# not just add sensorlog to the mosquitto group.
if [ ! -s "$CACERT" ]; then
    echo "copying $BROKER_CA -> $CACERT"
    cp "$BROKER_CA" "$CACERT"
fi

# Code is root-owned: the service cannot rewrite the script it runs.
chown -R root:root "$REPO"
chmod -R go-w "$REPO"
chmod 600 "$SECRET"
chown root:root "$SECRET"
chmod 644 "$CACERT"
chown root:root "$CACERT"

ln -sf "$REPO/sensorlog/deploy/sensorlog.service" /etc/systemd/system/sensorlog.service
systemctl daemon-reload

if systemctl is-active --quiet sensorlog; then
    systemctl restart sensorlog
else
    systemctl enable --now sensorlog
fi

[ -d .git ] && git log --oneline -1
printf 'sensorlog: %s\n' "$(systemctl is-active sensorlog || true)"
