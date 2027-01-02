- Reading the length a component reports about itself (`internal_delay_um
  = "auto"`) no longer replaces the active PDK (issue 181). When the
  active PDK could not build the component, the generic PDK was activated
  in its place without a word and gave nothing; now the active PDK stays
  and the component has no length, as before. With no PDK active at all
  the generic one is activated and asked, so that the first component
  asked for has its length too (it had none). No public or private
  circuit reaches either case today.
