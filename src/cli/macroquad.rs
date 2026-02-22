use std::collections::HashMap;

use macroquad::prelude::*;
use noise::{Fbm, MultiFractal, NoiseFn, Perlin};
use ordered_float::OrderedFloat;
use pathfinding::prelude::{astar, dijkstra_all};
use petgraph::visit::EdgeRef;
use petgraph::Graph;
use petgraph::graph::NodeIndex;

use crate::map_grid::MapGrid;

pub struct CameraControl {
    target: Vec2,
    zoom_ratio: f32,
}

impl Default for CameraControl {
    fn default() -> Self {
        Self { target: vec2(0., 0.), zoom_ratio: 0.04 }
    }
}

impl CameraControl {
    pub fn new(target: Vec2) -> Self {
        Self { target, ..Default::default() }
    }

    pub fn update(&mut self) -> bool {
        let mut changed = false;

        if mouse_wheel().1 != 0. {
            changed = true;
            self.zoom_ratio *= 1.004f32.powf(mouse_wheel().1);
        }

        if is_mouse_button_down(MouseButton::Right) {
            changed = true;
            self.target += mouse_delta_position() / vec2(self.zoom_ratio, self.zoom_ratio * screen_width() / screen_height());
        }

        set_camera(&self.camera());
        changed
    }

    pub fn camera(&self) -> Camera2D {
        let zoom = vec2(self.zoom_ratio, self.zoom_ratio * screen_width() / screen_height());

        Camera2D {
            target: self.target,
            zoom,
            ..Default::default()
        }
    }

    // pub fn pixel_width(&self) -> f32 {
    //     let camera = self.camera();
    //     let pos0 = camera.screen_to_world(vec2(0., 0.));
    //     let pos1 = camera.screen_to_world(vec2(1., 0.));
    //     let distance = pos1 - pos0;
    //     distance.length()
    // }
}

pub const fn octile_distance(src: IVec2, dst: IVec2) -> f32 {
    let dx = (src.x - dst.x).abs();
    let dy = (src.y - dst.y).abs();
    // note: this is octile distance formula with 2+2-3=1 cost instead of 2-sqrt(2)
    // (dx + dy - dx.min(dy)) as f32
    let min = if dx < dy { dx } else { dy };
    (2 * (dx + dy) - min) as f32
}

fn weight_at(map: &mut crate::map_grid::MapGrid<MapCell>, pos: IVec2) -> Option<f32> {
    let weight = map[(pos.x, pos.y).into()].value;
    if let Some(cell) = map.get_mut((pos.x, pos.y).into()) {
        cell.checked = true;
    }
    if weight >= 1. {
        return None;
    }
    Some(1.0 + weight * 10.)
}

fn find_path(map: &mut crate::map_grid::MapGrid<MapCell>, start: IVec2, end: IVec2) -> (Vec<IVec2>, f32, u32) {
    if map[(start.x, start.y).into()].value == f32::INFINITY {
        return (vec![], f32::INFINITY, 0);
    }
    if map[(end.x, end.y).into()].value == f32::INFINITY {
        return (vec![], f32::INFINITY, 0);
    }

    let mut counter = 0;
    let limit_search_nodes = 32768 * 4;
    let successors = |pos: &IVec2| {
        counter += 1;
        if counter > limit_search_nodes {
            return vec![];
        }
        let mut result = vec![];
        for (dx, dy) in [
            (-1,  0),
            ( 1,  0),
            ( 0, -1),
            ( 0,  1),
            (-1, -1),
            ( 1, -1),
            (-1,  1),
            ( 1,  1),
        ] {
            let w = octile_distance(IVec2::ZERO, IVec2::new(dx, dy));
            let dpos = IVec2::new(pos.x, pos.y) + IVec2::new(dx, dy);
            if let Some(w_mult) = weight_at(map, dpos) {
                result.push((dpos, OrderedFloat::from(w * w_mult)));
            }
        }
        result
    };
    let heuristic = |pos: &IVec2| {
        OrderedFloat::from(octile_distance(*pos, end))
    };
    let success_exact = |node: &IVec2| {
        *node == end
    };
    let result = astar(&start, successors, heuristic, success_exact);

    let Some((waypoints, cost)) = result else {
        return (vec![], f32::INFINITY, counter);
    };

    (waypoints, cost.into_inner(), counter)
}

fn find_portals_from_cluster_member(
    map: &mut crate::map_grid::MapGrid<MapCell>,
    cluster: &Cluster,
    cluster_graph: &Graph<IVec2, f32>,
    src: IVec2,
) -> HashMap<NodeIndex<u32>, f32> {
    let successors = |pos: &IVec2| {
        let mut result = vec![];
        for (dx, dy) in [
            (-1,  0),
            ( 1,  0),
            ( 0, -1),
            ( 0,  1),
            (-1, -1),
            ( 1, -1),
            (-1,  1),
            ( 1,  1),
        ] {
            if pos.x < cluster.min.x || pos.x > cluster.max.x + 1 || pos.y < cluster.min.y || pos.y > cluster.max.y + 1 {
                continue;
            }

            let w = octile_distance(IVec2::ZERO, IVec2::new(dx, dy));
            let dpos = IVec2::new(pos.x, pos.y) + IVec2::new(dx, dy);
            if let Some(w_mult) = weight_at(map, dpos) {
                result.push((dpos, OrderedFloat::from(w * w_mult)));
            }
        }
        result
    };

    // let pos = cluster_graph.node_weight(*src).unwrap();
    let weights = dijkstra_all(&src, successors);
    let mut result = HashMap::new();

    for dst in cluster.portals.iter() {
        let dst_pos = cluster_graph.node_weight(*dst).unwrap();
        if let Some(cost) = weights.get(dst_pos) {
            let cost = cost.1.into_inner();
            result.insert(*dst, cost);
            // cluster_graph.add_edge(*src, *dst, cost);
        }
    }

    result
}

fn find_path_hpa_abstract(
    map: &mut crate::map_grid::MapGrid<MapCell>,
    cluster_graph: &mut Graph<IVec2, f32>,
    cluster_map: &mut MapGrid<Cluster>,
    start: IVec2,
    end: IVec2,
) -> Vec<(IVec2, f32)> {
    let start_cluster = start / CLUSTER_SIZE;
    let end_cluster = end / CLUSTER_SIZE;

    if cluster_map.get((start_cluster.x, start_cluster.y).into()).is_none() {
        return vec![];
    }
    if cluster_map.get((end_cluster.x, end_cluster.y).into()).is_none() {
        return vec![];
    }

    let start_abstract = cluster_graph.add_node(start);
    let end_abstract = cluster_graph.add_node(end);

    cluster_map.get_mut(
        (start_cluster.x, start_cluster.y).into()
    ).unwrap().portals.push(start_abstract);
    cluster_map.get_mut(
        (end_cluster.x, end_cluster.y).into()
    ).unwrap().portals.push(end_abstract);

    let weights = find_portals_from_cluster_member(map, &cluster_map[(start_cluster.x, start_cluster.y).into()], cluster_graph, start);
    for (dst, cost) in weights.iter() {
        cluster_graph.add_edge(start_abstract, *dst, *cost);
    }
    let weights = find_portals_from_cluster_member(map, &cluster_map[(end_cluster.x, end_cluster.y).into()], cluster_graph, end);
    for (dst, cost) in weights.iter() {
        cluster_graph.add_edge(*dst, end_abstract, *cost);
    }



    let mut counter = 0;
    let limit_search_nodes = 32768;
    let successors = |node: &NodeIndex<u32>| {
        counter += 1;
        if counter > limit_search_nodes {
            return vec![];
        }
        let mut result = vec![];
        for edge in cluster_graph.edges(*node) {
            result.push((edge.target(), OrderedFloat::from(*edge.weight())));
        }
        result
    };
    let heuristic = |node: &NodeIndex<u32>| {
        let pos = cluster_graph.node_weight(*node).unwrap();
        OrderedFloat::from(octile_distance(*pos, end))
    };
    let success_exact = |node: &NodeIndex<u32>| {
        *node == end_abstract
    };
    let astar_result = astar(&start_abstract, successors, heuristic, success_exact);
    let mut result = vec![];
    if let Some((waypoints, total_cost)) = astar_result {
        let mut cost = total_cost.into_inner();
        let mut prev_node = None;
        for node in waypoints.iter() {
            if let Some(prev_node) = prev_node {
                cost -= *cluster_graph.edge_weight(cluster_graph.find_edge(prev_node, *node).unwrap()).unwrap();
            }
            result.push((*cluster_graph.node_weight(*node).unwrap(), cost));
            prev_node = Some(*node);
        }
    }


    assert!(cluster_graph.remove_node(end_abstract).is_some());
    assert!(cluster_graph.remove_node(start_abstract).is_some());
    cluster_map.get_mut(
        (end_cluster.x, end_cluster.y).into()
    ).unwrap().portals.pop();
    cluster_map.get_mut(
        (start_cluster.x, start_cluster.y).into()
    ).unwrap().portals.pop();

    result
}

fn find_path_hpa(
    map: &mut crate::map_grid::MapGrid<MapCell>,
    cluster_graph: &mut Graph<IVec2, f32>,
    cluster_map: &mut MapGrid<Cluster>,
    start: IVec2,
    end: IVec2,
) -> (Vec<(IVec2, f32)>, Vec<IVec2>, f32, u32) {
    if map[(start.x, start.y).into()].value == f32::INFINITY {
        return (vec![], vec![], f32::INFINITY, 0);
    }
    if map[(end.x, end.y).into()].value == f32::INFINITY {
        return (vec![], vec![], f32::INFINITY, 0);
    }

    let abstract_path = find_path_hpa_abstract(map, cluster_graph, cluster_map, start, end);
    if abstract_path.is_empty() {
        return (vec![], vec![], f32::INFINITY, 0);
    }

    for (_, v) in map.indexed_iter_mut() {
        v.checked = false;
    }

    let mut counter = 0;
    let limit_search_nodes = 32768 * 4;
    let successors = |pos: &IVec2| {
        counter += 1;
        if counter > limit_search_nodes {
            return vec![];
        }
        let mut result = vec![];
        for (dx, dy) in [
            (-1,  0),
            ( 1,  0),
            ( 0, -1),
            ( 0,  1),
            (-1, -1),
            ( 1, -1),
            (-1,  1),
            ( 1,  1),
        ] {
            let w = octile_distance(IVec2::ZERO, IVec2::new(dx, dy));
            let dpos = IVec2::new(pos.x, pos.y) + IVec2::new(dx, dy);
            if let Some(w_mult) = weight_at(map, dpos) {
                result.push((dpos, OrderedFloat::from(w * w_mult)));
            }
        }
        result
    };
    let heuristic = |pos: &IVec2| {
        let mut min = f32::INFINITY;
        let mut min_portal_idx = 0;
        let mut min_portal_cost = f32::INFINITY;
        for (idx, (wp_pos, _wp_cost)) in abstract_path.iter().enumerate() {
            let dist_wp = octile_distance(*pos, *wp_pos);
            if min_portal_cost > dist_wp {
                min_portal_cost = dist_wp;
                min_portal_idx = idx;
            }
        }

        for idx in [/*min_portal_idx as isize - 1,*/ min_portal_idx as isize, min_portal_idx as isize + 1] {
            if idx < 0 || idx >= abstract_path.len() as isize { continue; }
            let (wp_pos, wp_cost) = abstract_path[idx as usize];
            let mut dist_wp = octile_distance(*pos, wp_pos);

            if dist_wp > octile_distance(IVec2::ZERO, IVec2::new(CLUSTER_SIZE, CLUSTER_SIZE)) {
                dist_wp *= 10.;
            }

            min = min.min(dist_wp + wp_cost * 1.2);
        }
        OrderedFloat::from(min)
    };
    let success_exact = |node: &IVec2| {
        *node == end
    };
    let result = astar(&start, successors, heuristic, success_exact);

    let Some((waypoints, cost)) = result else {
        return (vec![], vec![], f32::INFINITY, counter);
    };

    (abstract_path, waypoints, cost.into_inner(), counter)
}

struct MapCell {
    value: f32,
    checked: bool,
    portal: bool,
}
impl Default for MapCell {
    fn default() -> Self {
        Self {
            value: f32::INFINITY,
            checked: false,
            portal: false,
        }
    }
}


#[derive(Debug, Default)]
struct Cluster {
    min: IVec2,
    max: IVec2,
    portals: Vec<NodeIndex<u32>>,
}

const CLUSTER_SIZE: i32 = 16;

fn calculate_portals(map: &mut crate::map_grid::MapGrid<MapCell>, pos: IVec2, axis: IVec2) -> Vec<IVec2> {
    // vec![pos + axis * CLUSTER_SIZE / 4, pos + axis * CLUSTER_SIZE * 3 / 4]

    let mut result = vec![];

    let mut start = pos;
    // let mut end = pos + axis * CLUSTER_SIZE;
    let mut min_weight = weight_at(map, start).unwrap_or(f32::INFINITY);
    let mut min_pos = start;

    for idx in 1..CLUSTER_SIZE {
        start += axis;
        let weight = weight_at(map, start).unwrap_or(f32::INFINITY);
        if weight < min_weight || (weight == min_weight && idx <= CLUSTER_SIZE / 2) {
            min_weight = weight;
            min_pos = start;
        }

        if weight == f32::INFINITY {
            if min_weight != f32::INFINITY {
                result.push(min_pos);
            }
            min_weight = f32::INFINITY;
        }
    }

    if min_weight != f32::INFINITY {
        result.push(min_pos);
    }

    result
}

#[macroquad::main("Northstar")]
pub async fn main() {
    fn draw_fn(map: &crate::map_grid::MapGrid<MapCell>, x: i32, y: i32) -> Color {
        if map[(x, y).into()].portal {
            return GREEN;
        }

        if map[(x, y).into()].checked {
            // return BLUE;
        }

        let value = map[(x, y).into()].value;
        let color = colorous::MAGMA.eval_continuous(value as f64);
        Color::from_rgba(color.r, color.g, color.b, 255)
    }

    fn draw_path(path: &[IVec2], map_center: Vec2, color: Color) {
        for points in path.windows(2) {
            let start = points[0];
            let end = points[1];
            let start_pos = vec2(start.x as f32, start.y as f32) - map_center;
            let end_pos = vec2(end.x as f32, end.y as f32) - map_center;
            draw_line(start_pos.x, start_pos.y, end_pos.x, end_pos.y, 0.5, color);
        }
    }

    let mut map = MapGrid::<MapCell>::new(1024, 1024);
    let map_width = map.width();
    let map_height = map.height();

    let fbm = Fbm::<Perlin>::new(1234)
        .set_octaves(3)
        .set_frequency(0.01);

    for x in 0..map_width as i32 {
        for y in 0..map_height as i32 {
            // let value = (x + y) as f32 / 400.;
            // let value = (value * 12.).round() / 12.;
            // map.set((x, y).into(), value);
            let value = fbm.get([x as f64, y as f64]) * 2.;
            let value = (value * 6.).round() / 6.;
            map.set((x, y).into(), MapCell {
                value: value.clamp(0., 1.) as f32,
                checked: false,
                portal: false,
            });
        }
    }

    let mut cluster_map = MapGrid::<Cluster>::new(map_width / CLUSTER_SIZE as u32, map_height / CLUSTER_SIZE as u32);
    let mut cluster_graph = Graph::<IVec2, f32>::new();

    for cx in 0..cluster_map.width() as i32 {
        for cy in 0..cluster_map.height() as i32 {
            cluster_map.get_mut((cx, cy).into()).unwrap().min = IVec2::new(cx * CLUSTER_SIZE, cy * CLUSTER_SIZE);
            cluster_map.get_mut((cx, cy).into()).unwrap().max = IVec2::new((cx + 1) * CLUSTER_SIZE - 1, (cy + 1) * CLUSTER_SIZE - 1);

            if cx != 0 {
                for portal in calculate_portals(
                    &mut map,
                    IVec2::new(cx * CLUSTER_SIZE, cy * CLUSTER_SIZE),
                    IVec2::Y,
                ) {
                    let id = cluster_graph.add_node(portal);
                    cluster_map.get_mut((cx, cy).into()).unwrap().portals.push(id);
                    cluster_map.get_mut((cx - 1, cy).into()).unwrap().portals.push(id);
                }
                // let x = cx * CLUSTER_SIZE;
                // let y = cy * CLUSTER_SIZE + CLUSTER_SIZE / 2;
                // let id = cluster_graph.add_node(IVec2::new(x, y));
                // cluster_map.get_mut((cx, cy).into()).unwrap().portals.push(id);
                // cluster_map.get_mut((cx - 1, cy).into()).unwrap().portals.push(id);
            }

            if cy != 0 {
                for portal in calculate_portals(
                    &mut map,
                    IVec2::new(cx * CLUSTER_SIZE, cy * CLUSTER_SIZE),
                    IVec2::X,
                ) {
                    let id = cluster_graph.add_node(portal);
                    cluster_map.get_mut((cx, cy).into()).unwrap().portals.push(id);
                    cluster_map.get_mut((cx, cy - 1).into()).unwrap().portals.push(id);
                }
            }
        }
    }

    let time = std::time::Instant::now();
    for (_cpos, value) in cluster_map.indexed_iter() {
        for src in value.portals.iter() {
            let pos = cluster_graph.node_weight(*src).unwrap();
            let weights = find_portals_from_cluster_member(&mut map, value, &cluster_graph, *pos);
            for (dst, cost) in weights.iter() {
                if *src == *dst { continue; }
                cluster_graph.add_edge(*src, *dst, *cost);
            }
        }
    }
    println!("precompute time: {:?}", time.elapsed());

    let mut camera = CameraControl::new(Vec2::ZERO);
    camera.zoom_ratio = 0.008;

    let mut selected_cell = IVec2::new(map_width as i32 / 2, map_height as i32 / 2);

    loop {
        clear_background(BLACK);
        let screen_width = screen_width();
        let screen_height = screen_height();

        camera.update();

        let map_center = vec2(map_width as f32 / 2., map_height as f32 / 2.);

        for x in 0..map_width {
            for y in 0..map_height {
                let pos = vec2(x as f32, y as f32) - map_center;

                let screen_pos_low = camera.camera().world_to_screen(pos - vec2(1., 1.) / 2.);
                let screen_pos_high = camera.camera().world_to_screen(pos + vec2(1., 1.) / 2.);
                if screen_pos_high.x < 0. || screen_pos_low.x > screen_width {
                    continue;
                }
                if screen_pos_high.y < 0. || screen_pos_low.y > screen_height {
                    continue;
                }
                let cell_size_screen = screen_pos_high.x - screen_pos_low.x;
                let poly_size = if cell_size_screen > 20. {
                    24
                } else if cell_size_screen > 10. {
                    16
                } else {
                    8
                };

                let color = draw_fn(&map, x as i32, y as i32);
                if color.a == 0. { continue; }
                if color.r == 0. && color.g == 0. && color.b == 0. { continue; }
                if cell_size_screen < 2. {
                    draw_rectangle(pos.x - 1. / 2., pos.y - 1. / 2., 1., 1., color);
                } else {
                    draw_poly(pos.x, pos.y, poly_size as u8, 1. / 2., 0., color);
                }
            }
        }

        if is_mouse_button_down(MouseButton::Left) {
            let (x, y) = mouse_position();
            let world_pos = camera.camera().screen_to_world(vec2(x, y)) + map_center;
            selected_cell = world_pos.round().as_ivec2();
        }



        for edge in cluster_graph.edge_indices() {
            let (n1, n2) = cluster_graph.edge_endpoints(edge).unwrap();
            let pos1 = cluster_graph.node_weight(n1).unwrap().as_vec2() - map_center;
            let pos2 = cluster_graph.node_weight(n2).unwrap().as_vec2() - map_center;
            let cost = cluster_graph.edge_weight(edge).unwrap();

            let color = colorous::MAGMA.eval_continuous(*cost as f64 / 200.);
            draw_line(pos1.x as f32, pos1.y as f32, pos2.x as f32, pos2.y as f32, 0.5, Color::from_rgba(color.r, color.g, color.b, 255));
        }
        for node in cluster_graph.node_indices() {
            let pos = cluster_graph.node_weight(node).unwrap().as_vec2() - map_center;
            draw_circle(pos.x as f32, pos.y as f32, 0.5, MAGENTA);
        }



        let (x, y) = mouse_position();
        let target_pos = camera.camera().screen_to_world(vec2(x, y)) + map_center;
        let time_astar = std::time::Instant::now();
        let (path, _cost, checked_cells_astar) = find_path(&mut map, selected_cell, target_pos.round().as_ivec2());
        let time_astar = time_astar.elapsed();
        draw_path(&path, map_center, RED);


        let time_hpa = std::time::Instant::now();
        // for i in 0..40 {
        //     let (abstract_path, path, _cost, checked_cells_hpa) = find_path_hpa(&mut map, &mut cluster_graph, &mut cluster_map, selected_cell, target_pos.round().as_ivec2());
        // }
        let (abstract_path, path, _cost, checked_cells_hpa) = find_path_hpa(&mut map, &mut cluster_graph, &mut cluster_map, selected_cell, target_pos.round().as_ivec2());
        let time_hpa = time_hpa.elapsed();
        draw_path(&abstract_path.iter().map(|(pos, _)| *pos).collect::<Vec<_>>(), map_center, LIME);
        draw_path(&path, map_center, GREEN);

        let pos = vec2(selected_cell.x as f32, selected_cell.y as f32) - map_center;
        draw_circle(pos.x, pos.y, 0.5, GREEN);

        set_default_camera();
        draw_text(&format!("checked {:?} cells in {:?} (astar)", checked_cells_astar, time_astar), 8., 16., 16., WHITE);
        draw_text(&format!("checked {:?} cells in {:?} (hpa)", checked_cells_hpa, time_hpa), 8., 32., 16., WHITE);

        next_frame().await;
    }
}
