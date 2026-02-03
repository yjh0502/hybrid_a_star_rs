pub fn mod2pi(angle: f64) -> f64 {
    let mut v = angle % (2.0 * std::f64::consts::PI);
    if v < -std::f64::consts::PI {
        v += 2.0 * std::f64::consts::PI;
    } else if v > std::f64::consts::PI {
        v -= 2.0 * std::f64::consts::PI;
    }
    v
}

pub fn clamp<T: PartialOrd + Copy>(value: T, bound1: T, bound2: T) -> T {
    let (min, max) = if bound1 > bound2 { (bound2, bound1) } else { (bound1, bound2) };
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

#[cfg(test)]
mod tests {
    use super::mod2pi;

    #[test]
    fn mod2pi_wraps_into_minus_pi_pi() {
        let pi = std::f64::consts::PI;
        assert!((mod2pi(0.0) - 0.0).abs() < 1e-9);
        assert!((mod2pi(2.0 * pi) - 0.0).abs() < 1e-9);
        assert!((mod2pi(3.0 * pi) - pi).abs() < 1e-9);
        assert!((mod2pi(-3.0 * pi) + pi).abs() < 1e-9);
    }
}
