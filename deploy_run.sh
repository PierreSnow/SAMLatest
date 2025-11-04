#!/bin/bash

#!/bin/bash
KEY="$HOME/.ssh/sam_deploy_key"
BINARY="/home/apolline/Documents/Drive/These/OSL/my_OSL/SAM/builddir/sam"
REMOTE="root@10.0.0.1"
REMOTE_PATH="/opt"

ssh -i "$KEY" "$REMOTE" 'if [ -e /opt/sam ]; then rm -R /opt/sam && echo "removed /opt/sam"; else echo "/opt/sam not found"; fi'

scp -i "$KEY" -O "$BINARY" "$REMOTE:$REMOTE_PATH"

ssh -i "$KEY" "$REMOTE"