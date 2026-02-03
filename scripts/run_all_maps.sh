#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
MAP_DIR="$ROOT/../Hybrid_A_Star/maps"
OUT_DIR="$ROOT/outputs"

mkdir -p "$OUT_DIR"
HTML="$OUT_DIR/index.html"

{
  echo "<!doctype html>"
  echo "<html lang=\"en\">"
  echo "<head>"
  echo "  <meta charset=\"utf-8\"/>"
  echo "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\"/>"
  echo "  <title>Hybrid A* SVG Results</title>"
  echo "  <style>"
  echo "    body { font-family: sans-serif; margin: 24px; background: #f7f4ef; color: #222; }"
  echo "    .grid { display: grid; grid-template-columns: repeat(auto-fill, minmax(420px, 1fr)); gap: 20px; }"
  echo "    .card { background: #fff; border-radius: 12px; padding: 12px; box-shadow: 0 2px 8px rgba(0,0,0,0.08); }"
  echo "    .card h2 { margin: 6px 0 10px; font-size: 16px; }"
  echo "    object, img { width: 100%; height: auto; border: 1px solid #ddd; border-radius: 8px; background: #fafafa; }"
  echo "    .error { color: #a30000; font-weight: bold; }"
  echo "  </style>"
  echo "</head>"
  echo "<body>"
  echo "  <h1>Hybrid A* Results</h1>"
  echo "  <p>Generated on $(date)</p>"
  echo "  <div class=\"grid\">"
} > "$HTML"

if ! ls "$MAP_DIR"/*.yaml >/dev/null 2>&1; then
  echo "No map YAML files found in $MAP_DIR" >&2
  exit 1
fi

for map in "$MAP_DIR"/*.yaml; do
  name="$(basename "$map" .yaml)"
  svg="$OUT_DIR/$name.svg"
  if cargo run --release --quiet -- --map "$map" --auto --allow-nondrivable --svg "$svg"; then
    {
      echo "    <div class=\"card\">"
      echo "      <h2>${name}</h2>"
      echo "      <object data=\"${name}.svg\" type=\"image/svg+xml\"></object>"
      echo "    </div>"
    } >> "$HTML"
  else
    {
      echo "    <div class=\"card\">"
      echo "      <h2>${name}</h2>"
      echo "      <div class=\"error\">Failed to generate SVG</div>"
      echo "    </div>"
    } >> "$HTML"
  fi
done

{
  echo "  </div>"
  echo "</body>"
  echo "</html>"
} >> "$HTML"

echo "SVGs saved to $OUT_DIR"
echo "HTML index: $HTML"
