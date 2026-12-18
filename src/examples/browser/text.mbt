///|
fn split_text(text : String, sep : Char) -> Array[String] {
  let out : Array[String] = []
  let mut buf = StringBuilder()
  for c in text.to_array() {
    if c == sep {
      out.push(buf.to_string())
      buf = StringBuilder()
    } else {
      buf.write_char(c)
    }
  }
  out.push(buf.to_string())
  out
}

///|
fn parse_int_text(text : String) -> Int32 {
  let cs = text.to_array()
  let mut i = 0
  let mut sign = 1
  if i < cs.length() && (cs[i] == '-' || cs[i] == '+') {
    if cs[i] == '-' {
      sign = -1
    }
    i = i + 1
  }
  let mut value = 0
  while i < cs.length() && cs[i] >= '0' && cs[i] <= '9' {
    value = value * 10 + (cs[i].to_int() - 48)
    i = i + 1
  }
  value * sign
}

///|
fn parse_double_text(text : String) -> Double {
  let cs = text.to_array()
  let mut i = 0
  let mut sign = 1.0
  if i < cs.length() && (cs[i] == '-' || cs[i] == '+') {
    if cs[i] == '-' {
      sign = -1.0
    }
    i = i + 1
  }
  let mut int_part = 0.0
  while i < cs.length() && cs[i] >= '0' && cs[i] <= '9' {
    int_part = int_part * 10.0 + (cs[i].to_int() - 48).to_double()
    i = i + 1
  }
  let mut frac = 0.0
  let mut scale = 1.0
  if i < cs.length() && cs[i] == '.' {
    i = i + 1
    while i < cs.length() && cs[i] >= '0' && cs[i] <= '9' {
      frac = frac * 10.0 + (cs[i].to_int() - 48).to_double()
      scale = scale * 10.0
      i = i + 1
    }
  }
  (int_part + frac / scale) * sign
}

///|
fn parse_blocked(text : String) -> Array[(Int32, Int32)] {
  let out : Array[(Int32, Int32)] = []
  if text.length() == 0 {
    return out
  }
  for item in split_text(text, ';') {
    if item.length() == 0 {
      continue
    }
    let parts = split_text(item, ',')
    if parts.length() == 2 {
      out.push((parse_int_text(parts[0]), parse_int_text(parts[1])))
    }
  }
  out
}
