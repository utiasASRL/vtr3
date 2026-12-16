#!/bin/bash
# Exit immediately if a command exits with a non-zero status
set -e

# Fetch host UID, GID, and Username from env variables, or default to 1000/asrl
USER_ID=${USER_ID:-1000}
GROUP_ID=${GROUP_ID:-1000}
USER_NAME=${USER_NAME:-asrl}

echo "Setting up container user: $USER_NAME ($USER_ID:$GROUP_ID)"

# Steps 1 and 2 tolerate another copy of this script creating the same group or
# user at the same moment (e.g. `docker exec ... entrypoint.sh` right after
# `docker run -d`): if creation fails but the group/user now exists, carry on.

# 1. Create the group if it doesn't exist
if ! getent group "$USER_NAME" >/dev/null; then
    groupadd -g "$GROUP_ID" "$USER_NAME" || getent group "$USER_NAME" >/dev/null
fi

# 2. Create the user if they don't exist
if ! id -u "$USER_NAME" >/dev/null 2>&1; then
    # -m creates the home directory (/home/username) internally
    useradd -u "$USER_ID" -g "$GROUP_ID" -m -s /bin/bash "$USER_NAME" \
        || id -u "$USER_NAME" >/dev/null 2>&1
    mkdir -p "/home/$USER_NAME"
else
    # If the user exists but home directory is missing, create it
    mkdir -p "/home/$USER_NAME"
fi

# 3. Ensure the home directory has the correct permissions
# Only fix files with the wrong owner, and only on the container's own
# filesystem: bind mounts such as $VTRSRC or data folders are neither walked
# (-xdev) nor chowned (find still lists a mount point itself, so skip any path
# on a different device than the home directory).
HOME_DEV=$(stat -c %d "/home/$USER_NAME")
find "/home/$USER_NAME" -xdev \( ! -user "$USER_ID" -o ! -group "$GROUP_ID" \) -print0 |
    while IFS= read -r -d '' f; do
        if [ "$(stat -c %d "$f")" = "$HOME_DEV" ]; then
            chown -h "$USER_ID:$GROUP_ID" "$f"
        fi
    done

export HOME="/home/$USER_NAME"
export VTRROOT=${HOME}/ASRL/vtr3
export VTRSRC=${VTRROOT}/src \
  VTRDATA=${VTRROOT}/data \
  VTRTEMP=${VTRROOT}/temp \
  VTRMODELS=${VTRROOT}/models \
  GRIZZLY=${VTRROOT}/grizzly \
  WARTHOG=${VTRROOT}/warthog \
  HUNTER=${VTRROOT}/hunter \

export VTRUI=${VTRSRC}/main/src/vtr_gui/vtr_gui/vtr-gui
source /opt/ros/humble/setup.bash

# 4. Step down from root and execute the CMD passed to the container
if [ -d $VTRSRC ]; then
    cd $VTRSRC
    if [ $# -eq 0 ]; then
        exec gosu "$USER_NAME" bash
    else
        exec gosu "$USER_NAME" "$@"
    fi
else
    echo "$VTRSRC is not mounted. Your container is not setup correctly. Please check vtr3 wiki."
    exit 1
fi