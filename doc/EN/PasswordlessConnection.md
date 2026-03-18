# SSH Key Login to Raspberry Pi (Passwordless)

This guide explains how to set up SSH key-based login from your computer to a Raspberry Pi without entering a password.

## 1. Generate an SSH key on your computer

Open a terminal (Linux, macOS, or WSL) and run:

```bash
mkdir -p ~/.ssh
chmod 700 ~/.ssh
```

```bash
ssh-keygen -t ed25519 -f ~/.ssh/raspi_key -C "raspi-access"
```

- When asked for a passphrase, press **Enter** twice for no passphrase.
- This creates:
    - Private key: `~/.ssh/raspi_key`
    - Public key: `~/.ssh/raspi_key.pub`

Set permissions:

```bash
chmod 600 ~/.ssh/raspi_key
chmod 644 ~/.ssh/raspi_key.pub
```

## 2. Copy the public key to the Raspberry Pi

Replace the placeholders:

- `USER` → your username on the Raspberry Pi (e.g., `pi` or `root`)
- `RASPI_IP` → the IP address of the Pi (e.g., `192.168.0.42`)

### Option A: Using `ssh-copy-id` (recommended)

```bash
ssh-copy-id -i ~/.ssh/raspi_key.pub USER@RASPI_IP
```

Enter the Raspberry Pi password once when prompted.

### Option B: Without `ssh-copy-id`

```bash
cat ~/.ssh/raspi_key.pub | ssh USER@RASPI_IP 'mkdir -p ~/.ssh && chmod 700 ~/.ssh && cat >> ~/.ssh/authorized_keys && chmod 600 ~/.ssh/authorized_keys'
```

Enter the password once.

## 3. Test passwordless login

```bash
ssh -i ~/.ssh/raspi_key USER@RASPI_IP
```

You should now get a shell on the Raspberry Pi **without** being asked for a password.

## 4. Optional: Short alias via SSH config

Create or edit `~/.ssh/config` on your computer (no file extension):

```bash
nano ~/.ssh/config
```

Add:

```
Host raspi
        HostName RASPI_IP
        User USER
        IdentityFile ~/.ssh/raspi_key
        IdentitiesOnly yes
```

Set correct permissions:

```bash
chmod 600 ~/.ssh/config
```

Now you can connect with:

```bash
ssh raspi
```



