---
venue: RAL
year: 2022
repo: tu-darmstadt-ros-pkg__robo_trace
url: https://github.com/tu-darmstadt-ros-pkg/robo_trace
commit: 60ce64d
paper: A Modular and Portable Black Box Recorder for Increased Transparency of Autonomous Service Robots
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.bash, docker/synthetic_publisher.py, docker/check_recording.py, docker/demo_params.yaml, docker/patches/*.patch (3)
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: synthetic
demo: records 20 s of synthetic camera/point-cloud/IMU/TF topics into MongoDB with the paper's experiment-A pipeline (marshalling, AES-256-CBC partial encryption of image data, SHA-256 hash chain, RSA signature), recomputes the hash chain independently, replays the recording with play and compares bytes
run_command: docker build --progress=plain -t osrr/tu-darmstadt-ros-pkg__robo_trace:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=101 osrr/tu-darmstadt-ros-pkg__robo_trace:demo
result: partial
result_detail: "synthetic 20 s recording: 3500/3500 messages stored (image 300, cloud 200, IMU 2000, TF 1000), all hashed+signed, hash chain verified 100%, image data AES-encrypted (921600 -> 921616 B), replay byte-identical 3500/3500; pipeline time median 1.21 ms (640x480 image, encrypted), 0.23 ms (16k-pt cloud), 0.08-0.09 ms (IMU/TF) on 3 CPUs; paper's experiments need unpublished rosbags and the paper is closed-access, so no comparison with its numbers"
fixes: apt source snapshots.ros.org (403) -> packages.ros.org; mongo-c-driver 1.17.7 + mongo-cxx-driver r3.6.7 from source with mnmlstc polyfill (code calls string_view::to_string); CMake 3.10 has no -S/-B; MongoDB server 4.4 instead of Ubuntu 3.6 (player's find uses allowDiskUse); invalid XML comment ("--") in robo_trace/package.xml stripped in build copy; CATKIN_ENABLE_TESTING=OFF (ros_babel_fish tests need rosapi); record --topic takes one value per flag; patch 1 Translation::advance ignores non-compound fields (Image.data encrypted as 0 bytes, pixel data lost); patch 2 unencrypted sub-messages of encrypted messages flattened (header lost on replay); patch 3 decrypted arrays assigned as pointer -> operator=(bool) -> replay crash; player needs a 'collection' key in __metadata__ that the recorder never writes (added by the checker)
image_size: 1.42 GB
build_minutes: 9
work_minutes: 110
date: "2026-12-19"
---

## Summary

RoboTrace is a ROS 1 (Melodic) black box recorder: like `rosbag record` it subscribes to topics,
but every message runs through a configurable pipeline (BSON marshalling, partial/full AES
encryption, SHA hash chain, RSA signature, downsampling) and is stored in MongoDB; a player
reverses the pipeline. I built it in Docker (ROS Melodic, MongoDB C/C++ drivers from source,
MongoDB Community server 4.4) and wrote a headless demo. The demo records synthetic sensor
streams with the paper's own experiment configuration (`cfg_exp_a.yaml`), checks the database,
recomputes the hash chain independently, replays the recording and compares the bytes.

Recording, hash chain and signature worked out of the box. The encryption/replay path had three
real upstream bugs. With the unpatched code, the image pixel data was **not stored at all**: a
16-byte AES padding block was stored instead of 921,600 bytes. Replaying an encrypted topic then
crashed. Three small patches in `docker/patches/` (switchable with `--build-arg APPLY_FIXES=0`)
fix this, and the demo now passes. Every replayed message is byte-identical to the original.

Result `partial`: the paper's experiments A-C replay the authors' Scout/TIAGo rosbags, which are
not published. The paper is closed-access (IEEE, no open-access copy found through Unpaywall or
Semantic Scholar), so I could not get its overhead/throughput numbers. **The processing times
below come from my own synthetic benchmark, not from the paper's setup.**

## Repository

- `robo_trace`: core library and executables `record`, `play`, `remote`. Per-message ingress/egress
  timestamps (`metadata.stamps`, in µs) are compiled in (`EVALUATION_CAPTURE_COURSE_TIMINIGS`).
- `robo_trace_openssl_plugin`: hash chain, signature, full/partial encryption stages (pluginlib).
- `robo_trace_msgs`, `robo_trace_ui_adaptor`, `robo_trace_ui` (RViz panel, not built).
- `robo_trace_evaluation`: Python runners for experiments A-C. They need `bags/2021-06-25-11-53-05.orig.bag`
  (Scout) and `bags/2021-07-20-11-43-00.bag` (TIAGo), which are not distributed.
- No Dockerfile and no CI. The README asks for ROS Melodic, ros_babel_fish, ddynamic_reconfigure and mongocxx.

## Steps

1. Read the READMEs, CMake files, `cfg/cfg_exp_a.yaml` (the experiments' configuration) and the evaluation runner
   (`roslaunch params.launch`, then `rosrun robo_trace record --topic <t> --db_name recording_<id>`, then `rosbag play`;
   it exports `metadata.stamps` from MongoDB to CSV).
2. Dockerfile on `ros:melodic-ros-base-bionic`. I ran every container with `--cpus=3` and
   `-e NVIDIA_VISIBLE_DEVICES=void`, and built with `MAKEFLAGS=-j3` / `make -j3` / `catkin_make -j3`.
   The host GPU was unavailable, but nothing here needs it.
3. Build errors and fixes:
   - `E: Failed to fetch http://snapshots.ros.org/melodic/final/ubuntu/dists/bionic/InRelease 403 Forbidden`:
     switched the source to packages.ros.org with the current `ros.key`.
   - `python-rospkg : Conflicts: python3-rospkg`: dropped python3-rospkg.
   - `CMake Error: The source directory "/opt/build/mongo-c-build" does not exist`: CMake 3.10 has no `-S/-B`,
     so I used mkdir/cd.
   - `catkin: The manifest contains invalid XML ... line 3`: `robo_trace/package.xml` has `--` inside an XML
     comment. `sed` strips it in the build copy only.
   - `Could not find ... "rosapi"` (ros_babel_fish tests): `-DCATKIN_ENABLE_TESTING=OFF`. ros_babel_fish is
     the kinetic branch, pinned at 51be4e2.
   - `container.cpp:53: 'std::basic_string_view<char>' has no member named 'to_string'`: I had built bsoncxx
     with `BSONCXX_POLY_USE_STD`. The code needs the mnmlstc/core polyfill, so I rebuilt with `BSONCXX_POLY_USE_MNMLSTC=ON`.
4. First demo run: `record` aborted with `too_many_positional_options_error`. `--topic` takes one value
   per flag (the upstream runner only ever passes one topic), so the demo passes `--topic` once per topic.
5. Recording then worked (all messages stored, hashed, signed), but the image document held
   `data: Binary(16 bytes)`. Cause: `Translation::advance()` only iterates over the members of a compound
   template. When the encryption target is a non-compound field (`Image.data`), it advances 0 bytes. The
   stage encrypts an empty block, then skips 0 bytes, so the pixel data is lost (and later fields would be
   mis-parsed). Fix: `docker/patches/translator_advance_field.patch` wraps a non-compound template in a
   one-field compound. Encrypted data is now 921,616 B (921,604 B serialized field + 12 B padding).
6. Replay with `rosrun robo_trace play`:
   - `cannot get utf8 from an uninitialized element`: the player reads `__metadata__.collection`, which the
     recorder never writes. Collections are named after the topic, so the checker adds the key before
     replaying. This is a DB-side workaround, not a patch.
   - `Unrecognized field 'allowDiskUse'` with Ubuntu's mongod 3.6: switched to the MongoDB Community 4.4.29 .deb
     (free, sha256-pinned).
   - `BabelFishException: Can not assign a boolean to a non-boolean ValueMessage!` on the image topic: the
     decryption stage does `deserialized[name] = ArrayMessage<T>::fromStream(...)`, which assigns a *pointer*
     and so resolves to `Message::operator=(bool)`. Fix: `partial_decryption_array_assign.patch` (copy the
     array, free it).
   - Replayed images were then 6 bytes short (empty `frame_id`, zero seq/stamp): in the partial-encryption
     forward stage, sub-messages with no encryption target (`Image.header`) are serialized into the parent
     BSON document instead of a sub-document. Fix: `partial_encryption_nested_compound.patch`.
7. With the 3 patches: PASS, and repeated runs give the same result. I rebuilt once with `APPLY_FIXES=0` to
   confirm the upstream behaviour: image stored as 16 bytes, `play` aborts with
   `Unexpected end of stream while reading message from stream!`, RESULT: FAIL.

## Result

Default `docker run` (20 s of data, 3 CPUs):

```
[demo] db version v4.4.29 and roscore are up
[demo] publisher finished: {"/scan_cloud": 200, "/camera/image_raw": 300, "/imu": 2000, "/tf": 1000}
[demo] recorder stopped (log: /out/record.log)
[demo] collections: [u'/camera/image_raw', u'/imu', u'/scan_cloud', u'/tf', u'__metadata__']
[demo] topic                pub  recv stored hashed signed  chain   med_ms  mean_ms   p95_ms replay  ident
[demo] /camera/image_raw    300   300    300    300    300    300     1.21     1.25     1.45    300    300
[demo] /scan_cloud          200   200    200    200    200    200     0.24     0.25     0.33    200    200
[demo] /imu                2000  2000   2000   2000   2000   2000     0.08     0.09     0.13   2000   2000
[demo] /tf                 1000  1000   1000   1000   1000   1000     0.09     0.10     0.15   1000   1000
[demo] image data: 921600 plaintext bytes -> 921616 stored bytes, encrypted: True
[demo] RESULT: PASS
```

Columns: published / received by the checker / stored documents / documents with a 32-byte SHA-256
hash / documents with a 128-byte RSA-1024 signature / documents whose hash matches
`SHA256(raw ROS bytes || previous hash)`, starting from the stored `initial_hash` / pipeline time
`egress - ingress` / replayed messages / replayed messages byte-identical to an original.

Stored sizes: image 277 MB, point cloud 39 MB, IMU 1.8 MB, TF 0.6 MB.

Without the patches (`APPLY_FIXES=0`), the image median falls to 0.59 ms because nothing is actually
encrypted. The image is stored as 16 bytes, and replay fails.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/tu-darmstadt-ros-pkg__robo_trace.git
cd tu-darmstadt-ros-pkg__robo_trace
docker build --progress=plain -t osrr/tu-darmstadt-ros-pkg__robo_trace:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=101 \
    osrr/tu-darmstadt-ros-pkg__robo_trace:demo
# keep the outputs (mongod data, logs, summary.json):
mkdir -p <out> && chmod 777 <out>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_OUT=/out -v <out>:/out \
    osrr/tu-darmstadt-ros-pkg__robo_trace:demo
# upstream behaviour without the three fixes:
docker build --build-arg APPLY_FIXES=0 -t osrr/tu-darmstadt-ros-pkg__robo_trace:upstream .
```

## Limitations / notes

- I could not compare with the paper's numbers. Its experiments (per-topic processing share/frequency,
  CPU/memory utilisation, processing time for the Scout and TIAGo topics) need the authors' rosbags, which
  are not published. The paper is closed-access, and I could not find a preprint. The timings above come
  from my own synthetic benchmark (4 topics at the same time, 3 CPUs) using the experiment-A configuration.
  They measure the in-recorder pipeline only (ingress to hand-off to the batch persistor), the same metric
  that `robo_trace_evaluation/src/export.py` exports.
- No message was lost at these rates (about 21 MB/s, mostly images). I did not stress-test higher loads.
- RSA signatures are present but cannot be checked externally: the per-run recorder key pair is only
  printed in the log and is not stored in the database. The hash chain was verified independently.
- The `collection` metadata key is added by the demo checker, not by a code patch. A real fix would make the
  recorder write it (or make the player fall back to the topic name).
- The paper's configuration also lists `ouster_ros-PacketMsg.buf` and `CompressedImage.data` as encryption
  targets. They are array fields too, so they hit the same bug as `Image.data`.
- The RViz UI package (`robo_trace_ui`) and the service-driven player (`remote`) were not exercised.

## Reviewer note (2026-12-19)
Verified from the run output. Patched run: /camera/image_raw 300/300 stored, hashed, signed, chain-verified, `image_data_stored_bytes` 921616 for 921600 plain (encrypted), replayed_identical 300/300; IMU 2000/2000 replayed identical; image median 1.21 ms. Unpatched build: `image_data_stored_bytes` 16, `image_data_encrypted` false, and replayed 0 on every topic, which confirms the pixel-loss and replay-crash findings. The demo stdout with the PASS line was not saved separately; the run output is the evidence. Partial stands: synthetic data and our own benchmark; the paper's rosbag experiments and numbers could not be compared (bags unpublished, paper closed-access).
Addendum (2026-12-19): the fork push's secret scan stopped on `docker/demo_params.yaml`, which carried a copy of the RSA demo private key. The key is identical to the one already tracked upstream in `robo_trace/cfg/{cfg_exp_a,cfg_exp_b,dummy,trace_tiago}.yaml`, but the copy was removed: `run_demo.bash` now reads `openssl_keys` from upstream `cfg_exp_a.yaml` (override with `UPSTREAM_CFG`) and loads it with `rosparam load` after the demo parameters. I rebuilt and reran the image: `[demo] RESULT: PASS`, image data 921600 -> 921616 B encrypted, and the full table is in the run output.
