#!/bin/sh
# Deploy sensorlog on murverket: fix ownership, refresh the unit, restart.
# Idempotent. Run as root, after pushing the code:
#
#   git push murverket master                                    # from the laptop
#   ssh root@murverket.hfgt47 /opt/sensor_now/sensorlog/deploy/install.sh
#
# It does NOT fetch anything. The push is what moves the code: /opt/sensor_now
# is a non-bare repo with receive.denyCurrentBranch=updateInstead, so the push
# updates the working tree directly. There is no remote here to pull from, and
# the earlier `git pull --ff-only` could only ever have failed -- under set -e
# it would have aborted the whole deploy.
#
# Also the way to set the box up from scratch: it creates the service user and
# tells you what is missing. See README.md for the one-time broker setup.
#
# It deliberately does NOT touch /var/lib/sensorlog. That is years of data, and
# a deploy script has no business writing there.
set -e

REPO=/opt/sensor_now
SECRET=/etc/sensorlog/mqtt.passwd
CACERT=/etc/mosquitto/ca_certificates/ca.crt
BROKER_CA=/etc/mosquitto/certs/ca.crt

cd "$REPO"

# A dirty worktree means the next push will be rejected by updateInstead, so
# say so now rather than after the code has silently stopped updating.
if [ -d .git ] && [ -n "$(git status --porcelain)" ]; then
    echo "WARNING: $REPO has local modifications; the next push will be refused:"
    git status --short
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
    echo "  # then, for user sensorlog in /etc/mosquitto/aclfile:"
    echo "  #   topic read  now/#"
    echo "  #   topic write sensorlog/#"
    echo "  #   topic write homeassistant/sensor/#"
    exit 1
fi

# The CA has to be somewhere the service user can actually reach. /etc/mosquitto
# /certs is drwxr-x--- root:mosquitto, so ca.crt's own 644 never comes into play
# from there -- see the comment in sensorlog.service.
if [ ! -r "$CACERT" ]; then
    echo "MISSING $CACERT -- the broker's CA needs to live where Debian puts CA"
    echo "certs, not next to the server key:"
    echo "  cp -a $BROKER_CA $CACERT"
    echo "  chown root:root $CACERT && chmod 644 $CACERT"
    exit 1
fi

# Code is root-owned: the service cannot rewrite the script it runs.
chown -R root:root "$REPO"
chmod -R go-w "$REPO"
chmod 600 "$SECRET"
chown root:root "$SECRET"

ln -sf "$REPO/sensorlog/deploy/sensorlog.service" /etc/systemd/system/sensorlog.service
systemctl daemon-reload

if systemctl is-active --quiet sensorlog; then
    systemctl restart sensorlog
else
    systemctl enable --now sensorlog
fi

# Guarded, not '[ -d .git ] && git log': as the last command of a set -e script
# that one exits 1 whenever .git is absent, failing a deploy that worked.
if [ -d .git ]; then
    git log --oneline -1
fi
printf 'sensorlog: %s\n' "$(systemctl is-active sensorlog || true)"
