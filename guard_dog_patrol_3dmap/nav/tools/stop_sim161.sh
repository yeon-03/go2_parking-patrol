#!/bin/bash
me=$$; pp=$PPID
pids=()
for d in /proc/[0-9]*; do
  p=${d#/proc/}
  [ "$p" = "$me" ] || [ "$p" = "$pp" ] && continue
  [ -O "$d" ] || continue
  if tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=161"; then pids+=("$p"); continue; fi
  tr '\0' ' ' < "$d/cmdline" 2>/dev/null | grep -q -- "--isaac" && pids+=("$p")
done
[ ${#pids[@]} -eq 0 ] && { echo "정리할 것 없음"; exit 0; }
kill -INT "${pids[@]}" 2>/dev/null; sleep 3
kill -TERM "${pids[@]}" 2>/dev/null; sleep 2
kill -KILL "${pids[@]}" 2>/dev/null
echo "정리 ${#pids[@]}개"
