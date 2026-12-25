#!/bin/sh
# Install only into the two writable APFS volumes of the temporary Mac image.
set -eu
export PATH=/usr/bin:/bin:/usr/sbin:/sbin
umask 022
[ "$(id -u)" = 0 ] || exit 1
[ "$#" = 10 ] || [ "$#" = 12 ] || exit 1
notice() { echo "$*…"; }

base=$(mktemp -d /private/tmp/pectin-volumes.XXXXXX)
system=$base/System
data=$base/Data
preboot=$base/Preboot
libraries=$base/Libraries
apps=$base/Apps
intel=$base/Intel
mounted=""
cleanup() {
    status=$?
    trap - EXIT
    for target in $mounted; do
        umount "$target" || status=1
    done
    rmdir "$system" "$data" "$preboot" "$libraries" "$apps" "$intel" "$base" || status=1
    if [ "$status" != 0 ]; then echo "Could not finish the temporary macOS image. The destination drive is unchanged." >&2; fi
    exit "$status"
}
trap cleanup EXIT
mkdir "$system" "$data" "$preboot" "$libraries" "$apps" "$intel"

mount_image() {
    device=$1
    uuid=$2
    target=$3
    mode=$4
    notice "Mounting ${target##*/} in the temporary image"
    echo "$device" | grep -Eq '^disk[0-9]+s[0-9]+$'
    info=$(diskutil info -plist "$device")
    [ "$(echo "$info" | plutil -extract BusProtocol raw -)" = "Disk Image" ]
    [ "$(echo "$info" | plutil -extract VolumeUUID raw -)" = "$uuid" ]
    mount_apfs -o "$mode,nobrowse,owners" "/dev/$device" "$target"
    mounted="$target $mounted"
    info=$(diskutil info -plist "$target")
    [ "$(echo "$info" | plutil -extract DeviceIdentifier raw -)" = "$device" ]
    if [ "$(echo "$info" | plutil -extract GlobalPermissionsEnabled raw -)" != true ]; then
        echo "File ownership is disabled on $device." >&2
        exit 1
    fi
}

mount_image "$1" "$2" "$system" rdonly
mount_image "$3" "$4" "$data" rw
mount_image "$5" "$6" "$preboot" rw
mount_image "$7" "$8" "$libraries" rdonly
mount_image "$9" "${10}" "$apps" rdonly
[ "$#" = 10 ] || mount_image "${11}" "${12}" "$intel" rdonly
[ ! -e "$data/private" ] && [ ! -e "$preboot/Cryptexes" ] || exit 1

if [ "$#" = 12 ]; then
    notice "Installing Rosetta 2 and the Intel system libraries"
    # Before the Data template, whose Library/Apple folder is protected.
    mkdir -p "$data/Library/Apple"
    ditto rosetta "$data/Library/Apple/usr"
    chown -R 0:0 "$data/Library"
    chmod -R u+rwX,go+rX,go-w "$data/Library"
    for file in libexec/oah/libRosettaRuntime lib/libRosettaAot.dylib; do
        codesign --verify --strict "$data/Library/Apple/usr/$file"
    done
    # The adapted translations replace Apple's.
    rosetta=$preboot/Cryptexes/Rosetta
    caches=System/Library/dyld
    mkdir -p "$rosetta/$caches"
    tar -C "$intel" --exclude "./$caches/*" -cf - . | tar -C "$rosetta" -xpf -
    for file in "$intel/$caches"/dyld_shared_cache_x86_64* translations/aot_shared_cache.*; do
        ditto "$file" "$rosetta/$caches/${file##*/}"
    done
    # In the source folder, root would own them and the installer could not delete them.
    chown 0:0 "$rosetta/$caches"/aot_shared_cache.*
    chmod 755 "$rosetta/$caches"/aot_shared_cache.*
    [ -s "$rosetta/$caches/dyld_shared_cache_x86_64" ] && [ -s "$rosetta/$caches/aot_shared_cache.0" ]
fi

notice "Installing macOS Data and Metal"
ditto "$system/System/Library/Templates/Data" "$data"
bundle=$data/Library/GPUBundles/PectinMetal.bundle
mkdir -p "$data/Library/GPUBundles"
ditto PectinMetal.bundle "$bundle"
chown -R 0:0 "$bundle"
chmod -R u+rwX,go+rX,go-w "$bundle"
codesign --verify --strict --all-architectures "$bundle"

notice "Installing system libraries and apps in Preboot"
mkdir -p "$preboot/Cryptexes/OS" "$preboot/Cryptexes/App"
ditto "$libraries" "$preboot/Cryptexes/OS"
ditto "$apps" "$preboot/Cryptexes/App"
[ -s "$preboot/Cryptexes/OS/System/Library/dyld/dyld_shared_cache_arm64e" ]
# Safari's links cross three volumes mounted outside their runtime paths.
[ "$(readlink "$data/Applications/Safari.app")" = "../System/Cryptexes/App/System/Applications/Safari.app" ]
[ "$(readlink "$system/System/Cryptexes/App")" = "../../System/Volumes/Preboot/Cryptexes/App" ]
safari=$preboot/Cryptexes/App/System/Applications/Safari.app
[ -x "$safari/Contents/MacOS/Safari" ]
codesign --verify --strict --all-architectures "$safari"

# The avatar picker can crash SecurityAgent, including after automatic login.
notice "Configuring name and password sign-in"
login=$data/Library/Preferences/com.apple.loginwindow.plist
[ -f "$login" ] || plutil -create binary1 "$login"
plutil -replace SHOWFULLNAME -bool true "$login"

if [ -f account.plist ]; then
    notice "Creating the requested account"
    name=$(plutil -extract name.0 raw account.plist)
    guid=$(plutil -extract generateduid.0 raw account.plist)
    echo "$name" | grep -Eq '^[a-z][a-z0-9_]{0,30}$'
    db=$data/private/var/db/dslocal/nodes/Default
    [ ! -e "$db/users/$name.plist" ]
    cp account.plist "$db/users/$name.plist"
    chown 0:0 "$db/users/$name.plist"
    chmod 600 "$db/users/$name.plist"
    for group in admin staff; do
        path="$db/groups/$group.plist"
        for field in users groupmembers; do
            plutil -extract "$field" raw "$path" >/dev/null 2>&1 || plutil -insert "$field" -array "$path"
        done
        plutil -insert users -string "$name" -append "$path"
        plutil -insert groupmembers -string "$guid" -append "$path"
    done
    home="$data/Users/$name"
    mkdir "$home"
    cp -Rp "$data/Library/User Template/Non_localized/." "$home/"
    chown -R 501:20 "$home"
    chmod 750 "$home"
    if [ -f authorized_keys ]; then
        notice "Installing SSH public key"
        mkdir "$home/.ssh"
        (umask 077; cp authorized_keys "$home/.ssh/authorized_keys")
        chown -R 501:20 "$home/.ssh"
        chmod 700 "$home/.ssh"
        chmod 600 "$home/.ssh/authorized_keys"
    fi
    touch "$data/private/var/db/.AppleSetupDone"
    if [ -f kcpassword ]; then
        notice "Setting up automatic login"
        plutil -replace autoLoginUser -string "$name" "$login"
        plutil -replace autoLoginUserUID -integer 501 "$login"
        [ ! -e "$data/private/etc/kcpassword" ]
        (umask 077; cp kcpassword "$data/private/etc/kcpassword")
        chown 0:0 "$data/private/etc/kcpassword"
        chmod 600 "$data/private/etc/kcpassword"
    fi
fi
chown 0:0 "$login"
chmod 644 "$login"
[ "$(plutil -extract SHOWFULLNAME raw "$login")" = true ]

# QuartzCore would allocate AGX-compressed surfaces, which V3D cannot read.
notice "Configuring WindowServer"
compositor=$data/Library/Preferences/com.apple.WindowServer.plist
[ -f "$compositor" ] || plutil -create binary1 "$compositor"
plutil -replace CAEnableIOSurfaceCompression -bool false "$compositor"
chown 0:0 "$compositor"
chmod 644 "$compositor"
[ "$(plutil -extract CAEnableIOSurfaceCompression raw "$compositor")" = false ]

# launchd keys are literal service labels. True means the job is disabled.
overrides=$data/private/var/db/com.apple.xpc.launchd/disabled.plist
[ -f "$overrides" ] || plutil -create binary1 "$overrides"
# On the Pi, fairplayd exits before it answers. Music would wait for it forever.
notice "Configuring Music"
plutil -replace 'com\.apple\.fairplayd' -bool true "$overrides"
if [ -f enable-ssh ]; then
    notice "Enabling Remote Login"
    plutil -replace 'com\.openssh\.sshd' -bool false "$overrides"
fi
chown 0:0 "$overrides"
chmod 644 "$overrides"
