#!/bin/sh
# Read only, on the Thor under macOS, as the logged-in user: does macOS see the pad (thor-pad=4) as a game controller?
#   sh thor-pad-gc-check.sh          state: kext, driver, GCController count, name, extendedGamepad
#   sh thor-pad-gc-check.sh press    the same, then 20 s of button changes: press A, B, X, Y once, one after the other
#   sh thor-pad-gc-check.sh selftest the script's own reading, on a software controller (any Mac)
MODE=${1:-state}
if [ "$MODE" != selftest ]; then
  echo "thor_pad_ctl: $(sysctl -n kern.thor_pad_ctl 2>&1)   (0 by label, 1 by position, 2 or 3: PocketDeck drives the pointer, games see nothing)"
  echo "kext loaded:  $(kmutil showloaded 2>/dev/null | grep -c AppleGameControllerPersonality)   (want 1)"
  ioreg -r -c AppleGCHIDUserEventDriver -l -w 0 | grep -E '\+-o AppleGCHID|"(GameControllerSupport|GameControllerCategory|HIDServiceSupport|ProductID)"' || echo "driver: AppleGCHIDUserEventDriver is NOT attached"
fi
T=$(mktemp) || exit 1
trap 'rm -f "$T"' EXIT
cat > "$T" <<'J'
ObjC.import('Foundation'); ObjC.import('GameController');
function run(argv) {
  const mode = argv[0], out = s => $.NSFileHandle.fileHandleWithStandardOutput.writeData($(s + '\n').dataUsingEncoding(4));
  const spin = t => $.NSRunLoop.currentRunLoop.runUntilDate($.NSDate.dateWithTimeIntervalSinceNow(t));
  $.GCController.setShouldMonitorBackgroundEvents(true);           // this process is never the front app
  const soft = mode === 'selftest' ? $.GCController.controllerWithExtendedGamepad : null;
  let list = [];
  for (let i = 0; i < 50 && !list.length; ++i) {
    spin(0.1);
    const a = $.GCController.controllers;
    list = soft ? [soft] : Array.from({length: Number(a.count)}, (_, k) => a.objectAtIndex(k));
  }
  out('GCController count: ' + list.length);
  let pad = null;
  for (const c of list) {
    const g = c.extendedGamepad, ok = !g.isNil();
    out('  name "' + ObjC.unwrap(c.vendorName) + '", category "' + ObjC.unwrap(c.productCategory) + '", extendedGamepad ' + (ok ? 'yes' : 'NO'));
    if (ok && !pad) pad = g;
  }
  if (!pad) {out('RESULT: FAIL'); return;}
  if (mode === 'state') {out('RESULT: PASS (controller listed; run with "press" for the buttons)'); return;}
  const b = {A: 'buttonA', B: 'buttonB', X: 'buttonX', Y: 'buttonY', L1: 'leftShoulder', R1: 'rightShoulder', L2: 'leftTrigger', R2: 'rightTrigger',
             Menu: 'buttonMenu', Options: 'buttonOptions', Home: 'buttonHome', L3: 'leftThumbstickButton', R3: 'rightThumbstickButton'};
  const read = () => {
    const r = {};
    for (const n in b) {const e = pad[b[n]]; if (!e.isNil()) r[n] = e.value > 0.5 ? 1 : 0;}
    for (const d of ['up', 'down', 'left', 'right']) r['D-' + d] = pad.dpad[d].value > 0.5 ? 1 : 0;
    for (const [n, s] of [['LS', pad.leftThumbstick], ['RS', pad.rightThumbstick]]) for (const x of ['xAxis', 'yAxis']) {
      const v = s[x].value; r[n + x[0]] = v > 0.6 ? '+' : v < -0.6 ? '-' : 0;
    }
    return r;
  };
  let old = read(), t0 = Date.now(), seen = [];
  out('Press A, B, X, Y once, one after the other (20 s). Printed letter -> what games get:');
  const end = soft ? 1 : 20;
  for (let step = 0; Date.now() - t0 < end * 1000; ++step) {
    if (soft) {pad.buttonB.setValue(step % 10 < 5 ? 0 : 1); pad.leftThumbstick.yAxis.setValue(step % 10 < 5 ? 0 : -1);}
    spin(0.01);
    const now = read();
    for (const n in now) if (now[n] !== old[n]) {
      out('  ' + ((Date.now() - t0) / 1000).toFixed(2) + ' s  ' + n + ' ' + (now[n] === 1 ? 'down' : now[n] === 0 ? 'released' : now[n]));
      if (now[n] === 1) seen.push(n);
    }
    old = now;
  }
  out('order: ' + (seen.join(' ') || 'nothing') + '\nRESULT: ' + (soft ? (seen[0] === 'B' ? 'PASS' : 'FAIL') : seen.slice(0, 4).join('') === 'ABXY' ? 'PASS' : 'compare the order with what you pressed'));
}
J
osascript -l JavaScript "$T" "$MODE"
