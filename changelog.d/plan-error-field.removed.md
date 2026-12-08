- `CrossingPlanInfo.error` is removed. Its one writer was the branch that
  let a guided session run without a plan, which is an error since review
  finding `B6-04` was closed; nothing read the field.
