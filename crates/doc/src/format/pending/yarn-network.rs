//! Structures store yarn carrier, column and row counts, crossing tile, end closures
//! layer operation, spline stations and FFD nodes. Absent fields keep regional replacement and no carrier.
//! Optional weave_json embeds a Gitterburg.Weave/1 path graph. No paths are resolved on load.
//! Older readers warn and preserve unfamiliar fields on save.
