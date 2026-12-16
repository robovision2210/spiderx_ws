#!/usr/bin/env bash
# Copy one M7/M8/M9 simulation run (scripts/m7/run_sim.sh --run DIR) into an evidence folder:
# the driver's events, summary and map as they are; its streams, the launch log and the
# locomotion node's evidence gzipped (gzip -n: reproducible); SHA256SUMS over the result.
#   collect_evidence.sh RUN_DIR DEST_DIR
set -eu
RUN=$1; DEST=$2
[ -d "$RUN/driver" ] || { echo "collect_evidence.sh: $RUN/driver not found" >&2; exit 2; }
mkdir -p "$DEST/driver" "$DEST/logs"
for f in events.jsonl summary.json map.yaml map.pgm; do
  [ -f "$RUN/driver/$f" ] && cp "$RUN/driver/$f" "$DEST/driver/"
done
for f in "$RUN"/driver/*.jsonl; do
  b=$(basename "$f")
  [ "$b" = events.jsonl ] && continue
  gzip -n -9 -c "$f" > "$DEST/driver/$b.gz"
done
for f in run_sim.log driver.log; do [ -f "$RUN/$f" ] && cp "$RUN/$f" "$DEST/logs/"; done
[ -f "$RUN/launch.log" ] && gzip -n -9 -c "$RUN/launch.log" > "$DEST/logs/launch.log.gz"
if [ -d "$RUN/node" ]; then
  tar --sort=name --mtime=@0 --owner=0 --group=0 --numeric-owner -C "$RUN" -cf - node \
    | gzip -n -9 > "$DEST/logs/node_evidence.tar.gz"
fi
(cd "$DEST" && find . -type f ! -name SHA256SUMS | LC_ALL=C sort | xargs sha256sum > SHA256SUMS)
echo "collected $(wc -l < "$DEST/SHA256SUMS") files into $DEST"
