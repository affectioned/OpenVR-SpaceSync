# SSH to the Steam Frame

Only needed for developing the Frame-side service, not for using it: the
install is one line pasted into Konsole on the Frame (see the main README).

Setting up SSH to a Steam Frame (sshd, keys, the `steamos` user, finding its
address) is covered step by step in the rsvr-apps guide:
<https://github.com/rsvr-apps/steam-frame-ssh>

Useful once you're in:

```
systemctl --user status spacesync-framelink
journalctl --user -u spacesync-framelink -f
```
