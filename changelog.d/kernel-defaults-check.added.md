- Three tests hold the defaults of the kernel's settings together: the
  default configuration of the package, and the binding's class built
  without an argument, must equal the kernel's own default
  (`RouterConfig.equals_kernel_default` of the binding). Before, a default
  changed in one of the three places was found by no check (issue 48).
