"""
vorschau.py
-----------
Doppelklick oder:  python vorschau.py

Macht alles automatisch:
  1. Liest src/07_web_dashboard.h (relativ zu diesem Skript)
  2. Extrahiert das HTML aus R"rawliteral(...)"
  3. Fuegt Demo-Daten ein (Gauge/Tiles/Messwerte bewegen sich)
  4. Speichert IMMER als dashboard_vorschau.html
  5. Oeffnet die Datei sofort im Browser
"""

import re
import webbrowser
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
HEADER = SCRIPT_DIR / "src" / "07_web_dashboard.h"
OUTPUT = SCRIPT_DIR / "dashboard_vorschau.html"

# Demo-Daten: wird direkt nach dem ersten <script> eingefuegt.
# Simuliert fetch(), damit die Seite lokal "lebt".
DEMO_JS = """
/* ==== DEMO-MODUS (nur Vorschau, auf ESP nicht vorhanden) ==== */
const DEMO = true;
{
  let demoAssist = 20;
  const demoTelemetry = () => {
    demoAssist = Math.max(0, Math.min(100, demoAssist + (Math.random() * 16 - 8)));
    return {
      configMode: true, canMotorOnline: true, controlMode: 2,
      wheelCircMm: 2100,
      motorSpeed: 26 + Math.round(Math.random() * 3),
      motorPower: Math.round(demoAssist),
      motorTemperature: 34, motorStatus: 0,
      motorVoltage: 49800 + Math.round(Math.random() * 300 - 150),
      rawTorque: 12 + Math.round(Math.random() * 6),
      motorlevel: Math.round(demoAssist),
      testLevel: 0, brakePressed: false,
      currentMotorPower: Math.round(demoAssist * 3.2)
    };
  };
  const demoRegs = {
    '32-32': 104, '32-17': 26, '32-20': 48, '32-22': 34, '32-33': 14,
    '32-71': 0, '32-112': 195, '32-113': 104, '32-114': 47, '32-115': 16,
    '32-116': 19, '32-117': 136, '32-122': 117, '32-123': 48,
    '32-124': 39, '32-125': 16, '32-132': 4, '32-133': 121,
    '32-134': 0, '32-135': 87, '32-139': 25, '32-206': 100,
    '32-68': 8, '32-69': 52, '32-196': 8, '32-197': 52,
    '32-200': 5, '32-201': 115, '32-208': 1, '32-209': 44,
    '32-210': 22, '32-211': 3, '32-196': 8,
    '32-196': 8, '32-197': 52, '32-198': 6, '32-199': 26,
    '32-200': 5, '32-201': 115, '32-202': 1, '32-203': 145,
    '32-204': 0, '32-205': 96, '32-206': 100, '32-207': 0,
    '32-208': 1, '32-209': 44, '32-210': 22, '32-211': 3,
    '16-48': 72, '16-166': 197, '16-167': 44, '16-30': 0, '16-31': 250
  };
  window.fetch = async (url, opts) => {
    if (url === '/api/telemetry') return { json: async () => demoTelemetry() };
    if (url.startsWith('/api/read')) {
      const q = new URLSearchParams(url.split('?')[1]);
      const key = q.get('id') + '-' + q.get('reg');
      return { json: async () => ({ success: key in demoRegs, val: demoRegs[key] || 0 }) };
    }
    return { json: async () => ({ success: true }), status: 200, responseText: '' };
  };
}
/* ==== DEMO ENDE ==== */
"""


def main() -> None:
    if not HEADER.exists():
        print(f"FEHLER: {HEADER} nicht gefunden.")
        print("Lege vorschau.py in den Projektordner (neben src/).")
        input("Enter zum Beenden...")
        return

    content = HEADER.read_text(encoding="utf-8", errors="replace")
    match = re.search(r'R"rawliteral\((.*?)\)rawliteral"', content, re.DOTALL)
    if not match:
        print("FEHLER: Kein R\"rawliteral(...)\" gefunden.")
        input("Enter zum Beenden...")
        return

    html = match.group(1).strip()

    # Demo-JS direkt nach dem ersten <script> einklinken
    html = html.replace("<script>", "<script>" + DEMO_JS, 1)

    OUTPUT.write_text(html, encoding="utf-8")
    print(f"OK: {OUTPUT.name} erstellt ({len(html)} Zeichen)")
    webbrowser.open(OUTPUT.as_uri())


if __name__ == "__main__":
    main()
