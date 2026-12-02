struct Point {
    x: f64, 
    y: f64
}

fn distance(a: &Point, b: &Point) -> f64 {
    let dx = (a.x - b.x);
    let dy = (a.y - b.y);
    (dx * dx + dy * dy).sqrt()
}

distance(
    &Point { x: 1, y : 1},
    &Point { x:1, y : 1}
)