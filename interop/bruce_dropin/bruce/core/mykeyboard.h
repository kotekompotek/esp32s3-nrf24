#pragma once
enum BruceKey { AnyKeyPress, EscPress, KPrev, KNext, KSel };
// Headless harness: report a key so Bruce's wait-for-key loops fall straight
// through instead of blocking.
bool check(BruceKey k);
