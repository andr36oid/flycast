#!/usr/bin/env bash
set -euo pipefail

src=/andr36oid/work/forks/flycast-a35
work=/srv/flycast-a35
out=/andr36oid/work/reports/flycast-a35
sdk=/opt/android-sdk
build_tools=$sdk/build-tools/36.0.0
key=/andr36oid/keys/flycast-andr36oid.jks
password=/andr36oid/keys/flycast-andr36oid.pass
name=${1:?Usage: build.sh NAME [generate|PROFDATA]}
profile=${2-"$src/andr36oid/training-combined.profdata"}
if [[ -n $profile && $profile != generate ]]; then
    profile=$(realpath -- "$profile")
    "$sdk/ndk/28.2.13676358/toolchains/llvm/prebuilt/linux-x86_64/bin/llvm-profdata" show "$profile" >/dev/null
fi

mkdir -p "$work/$name" "$out" "$work/tmp"
exec 9>"$work/build.lock"
flock -n 9
export TMPDIR="$work/tmp"

while :; do
    memory=$(free -g)
    printf '%s\n' "$memory"
    available=$(awk '/^Mem:/ { print $7 }' <<<"$memory")
    [[ $available =~ ^[0-9]+$ ]]
    if (( available >= 60 )); then
        break
    fi
    sleep 30
done

if [[ ! -e $key && ! -e $password ]]; then
    umask 077
    openssl rand -hex 32 > "$password"
    keytool -genkeypair -keystore "$key" -storetype JKS -alias flycast \
        -storepass:file "$password" -keypass:file "$password" \
        -keyalg RSA -keysize 3072 -validity 10000 -dname "CN=Flycast andr36oid"
fi
test -s "$key" && test -s "$password"

cd "$src/shell/android-studio"
nice -n 15 env ANDROID_HOME="$sdk" ANDROID_SDK_ROOT="$sdk" CMAKE_BUILD_PARALLEL_LEVEL=6 \
    /opt/gradle-9.4.1/bin/gradle --no-daemon --max-workers=2 --console=plain \
    "-Dorg.gradle.jvmargs=-Xmx4g -XX:ActiveProcessorCount=6 -Dfile.encoding=UTF-8 -Djava.io.tmpdir=$TMPDIR" \
    "-PflycastBuildDir=$work/$name/build" "-PflycastPgo=$profile" \
    "-PflycastThinLto=${FLYCAST_THIN_LTO:-OFF}" \
    "-PflycastJitMap=${FLYCAST_JIT_MAP:-OFF}" \
    "-PflycastAicaWorker=${FLYCAST_AICA_WORKER:-OFF}" \
    "-PflycastAicaProbe=${FLYCAST_AICA_PROBE:-OFF}" \
    "-PflycastAicaBatched=${FLYCAST_AICA_BATCHED:-OFF}" \
    "-PflycastAicaBatchSize=${FLYCAST_AICA_BATCH_SIZE:-44}" \
    "-PflycastAicaDeferred=${FLYCAST_AICA_DEFERRED:-ON}" \
    "-PflycastFightJit=${FLYCAST_FIGHT_JIT:-ON}" \
    "-PflycastTaWorker=${FLYCAST_TA_WORKER:-ON}" \
    "-PflycastMali=${FLYCAST_MALI:-ON}" \
    "-PflycastRegisterCycles=${FLYCAST_REGISTER_CYCLES:-ON}" :flycast:assembleRelease
"$build_tools/apksigner" sign --v4-signing-enabled false --ks "$key" --ks-key-alias flycast \
    --ks-pass "file:$password" \
    --out "$out/Flycast-$name.apk" "$work/$name/build/outputs/apk/release/flycast-release-unsigned.apk"
"$build_tools/apksigner" verify --print-certs "$out/Flycast-$name.apk"
sha256sum "$out/Flycast-$name.apk"
