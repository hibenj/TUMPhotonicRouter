- The local page moves, turns and mirrors the components of a circuit given
  as a GDS and draws and removes its nets (issue 42, design note 0014, slice
  4). Before, the page refused to move them. No placement file names a GDS:
  every save of such a circuit writes the whole circuit under a name of its
  own, for which the page proposes the next number (`chip_2` for `chip`),
  and the file it was read from is not written. A GDS whose top cell draws
  shapes of its own is still not changed on the page, and the page says why.
