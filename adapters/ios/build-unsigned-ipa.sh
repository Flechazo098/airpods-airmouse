#!/usr/bin/env bash
set -euo pipefail

project_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
output="${1:-$project_dir/dist/AirPodsMotion-unsigned.ipa}"
mkdir -p -- "$(dirname -- "$output")"
output="$(cd -- "$(dirname -- "$output")" && pwd)/$(basename -- "$output")"

staging="$(mktemp -d)"
trap 'rm -rf -- "$staging"' EXIT

xcodebuild -project "$project_dir/AirPodsMotion.xcodeproj" \
    -scheme AirPodsMotion -configuration Release \
    -destination 'generic/platform=iOS' -derivedDataPath "$staging/Build" \
    CODE_SIGNING_ALLOWED=NO CODE_SIGNING_REQUIRED=NO build

app="$staging/Build/Build/Products/Release-iphoneos/AirPodsMotion.app"
test -x "$app/AirPodsMotion"
test ! -e "$app/embedded.mobileprovision"
mkdir -- "$staging/Payload"
ditto "$app" "$staging/Payload/AirPodsMotion.app"
ditto -c -k --keepParent "$staging/Payload" "$staging/AirPodsMotion-unsigned.ipa"
unzip -tq "$staging/AirPodsMotion-unsigned.ipa"
mv -f -- "$staging/AirPodsMotion-unsigned.ipa" "$output"
printf 'IPA: %s\n' "$output"
