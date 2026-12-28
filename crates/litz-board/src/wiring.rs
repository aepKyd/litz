//! The level of every net, with the passive parts between them solved as a
//! network.
//!
//! A resistor or a closed contact is not a driver: it has no level of its own,
//! only the levels of what it joins. Closed contacts make two nets one
//! conductor. Resistors form a divider network whose fixed points are the
//! strongly driven nets, and a weak drive is a resistor to a rail. Solving the
//! network as a whole, instead of letting each part repeat what it last saw,
//! means nothing can hold a level that no driver supplies.

use crate::flatten::{Endpoint, FlatBoard};
use litz_core::{Drive, Level, Part, PinId, Strength};
use std::collections::BTreeMap;

/// What a weak drive is worth: a chip's internal pull-up, 20–50 kΩ on an AVR
/// and about 45 kΩ on an ESP32.
const PULL_OHMS: f64 = 40_000.0;

/// The load an unpowered rail or chip presents. Low enough that a pull-up from
/// a live board does not lift it.
const DEAD_OHMS: f64 = 100.0;

/// Input thresholds as a fraction of the supply. Between them the level is not
/// defined and the net reads as floating.
const LOW_BELOW: f64 = 0.3;
const HIGH_ABOVE: f64 = 0.6;

/// Which net each part pin is on, in one table so a lookup is an index.
pub(crate) struct Wiring {
    first_pin: Vec<usize>,
    net: Vec<Option<u16>>,
}

impl Wiring {
    pub(crate) fn new(flat: &FlatBoard) -> Self {
        let mut first_pin = Vec::with_capacity(flat.parts.len());
        let mut pins = 0;
        for part in &flat.parts {
            first_pin.push(pins);
            pins += part.pins.len();
        }
        let mut net = vec![None; pins];
        for (id, members) in flat.nets.iter().enumerate() {
            for endpoint in members {
                if let Endpoint::Part { part, pin } = *endpoint {
                    net[first_pin[usize::from(part)] + usize::from(pin)] = Some(id as u16);
                }
            }
        }
        Self { first_pin, net }
    }

    fn slot(&self, part: usize, pin: PinId) -> usize {
        self.first_pin[part] + usize::from(pin.0)
    }
}

/// Everything outside the wiring that decides a level.
pub(crate) struct Drivers<'a> {
    pub flat: &'a FlatBoard,
    pub chips: &'a BTreeMap<(u16, u8), Drive>,
    pub parts: &'a [Box<dyn Part>],
    pub powered: &'a [bool],
    pub power_switch: &'a [bool],
}

/// The settled levels, and each net whose strong drivers disagree.
pub(crate) struct Solved {
    pub levels: Vec<Level>,
    pub shorts: Vec<(u16, String)>,
}

/// One conductor: a net, or several joined by closed contacts.
#[derive(Clone, Default)]
struct Node {
    strong: Option<(Level, Endpoint)>,
    short: Option<String>,
    /// Conductance to the supply and to ground from weak drives.
    up: f64,
    down: f64,
}

impl Node {
    /// The voltage a strong driver fixes, as a fraction of the supply.
    fn fixed(&self) -> Option<f64> {
        self.strong
            .map(|(level, _)| if level == Level::High { 1.0 } else { 0.0 })
    }
}

fn root(parent: &mut [usize], mut at: usize) -> usize {
    while parent[at] != at {
        parent[at] = parent[parent[at]];
        at = parent[at];
    }
    at
}

fn level_of(up: f64, total: f64) -> Level {
    if total <= 0.0 {
        return Level::HighZ;
    }
    match up / total {
        v if v >= HIGH_ABOVE => Level::High,
        v if v <= LOW_BELOW => Level::Low,
        _ => Level::HighZ,
    }
}

pub(crate) fn solve(wiring: &Wiring, drivers: &Drivers<'_>) -> Solved {
    let nets = &drivers.flat.nets;
    let mut parent: Vec<usize> = (0..nets.len()).collect();
    let mut linked = vec![false; wiring.net.len()];
    let mut resistors: Vec<(usize, usize, f64)> = Vec::new();
    for (index, part) in drivers.parts.iter().enumerate() {
        part.links(&mut |a, b, ohms| {
            let (a, b) = (wiring.slot(index, a), wiring.slot(index, b));
            linked[a] = true;
            linked[b] = true;
            let (Some(a), Some(b)) = (wiring.net[a], wiring.net[b]) else {
                return;
            };
            let (a, b) = (usize::from(a), usize::from(b));
            match ohms {
                Some(ohms) => resistors.push((a, b, 1.0 / ohms.max(1e-3))),
                None => {
                    let (a, b) = (root(&mut parent, a), root(&mut parent, b));
                    parent[a.max(b)] = a.min(b);
                }
            }
        });
    }

    let mut nodes = vec![Node::default(); nets.len()];
    for (id, members) in nets.iter().enumerate() {
        let node = &mut nodes[root(&mut parent, id)];
        for &endpoint in members {
            if let Endpoint::Part { part, pin } = endpoint
                && linked[wiring.slot(usize::from(part), PinId(pin))]
            {
                continue;
            }
            drive_node(node, drivers, endpoint);
        }
    }

    let mut levels: Vec<Level> = nodes
        .iter()
        .map(|node| match (&node.short, node.strong) {
            (Some(_), _) => Level::HighZ,
            (None, Some((level, _))) => level,
            (None, None) => level_of(node.up, node.up + node.down),
        })
        .collect();
    for edge in &mut resistors {
        edge.0 = root(&mut parent, edge.0);
        edge.1 = root(&mut parent, edge.1);
    }
    // A shorted net has no voltage to pass on.
    resistors.retain(|&(a, b, _)| a != b && nodes[a].short.is_none() && nodes[b].short.is_none());
    solve_resistors(&nodes, &resistors, &mut levels);

    let shorts = nodes
        .iter()
        .enumerate()
        .filter_map(|(id, node)| Some((id as u16, node.short.clone()?)))
        .collect();
    let levels = (0..nets.len())
        .map(|id| levels[root(&mut parent, id)])
        .collect();
    Solved { levels, shorts }
}

/// Add one endpoint's drive to its conductor.
fn drive_node(node: &mut Node, drivers: &Drivers<'_>, endpoint: Endpoint) {
    let live = |flags: &[bool], board: u16| flags.get(usize::from(board)).copied().unwrap_or(true);
    let drive = match endpoint {
        Endpoint::Chip(_) | Endpoint::ChipOn { .. } => {
            // `chip_pin` never fails for these two arms; the board index is
            // what keeps two GPIO 4s apart in the drive map.
            let (board, gpio) = endpoint.chip_pin().expect("chip endpoint");
            if !live(drivers.powered, board) {
                // A chip that has lost power holds nothing back: its pads load
                // toward ground through their protection diodes.
                node.down += 1.0 / DEAD_OHMS;
                return;
            }
            drivers
                .chips
                .get(&(board, gpio))
                .copied()
                .unwrap_or(Drive::HIGH_Z)
        }
        Endpoint::Part { part, pin } => drivers.parts[usize::from(part)].drive(PinId(pin)),
        Endpoint::Rail(rail) => Drive::strong(rail.level()),
        Endpoint::BoardRail { board, rail } => {
            let live = match rail {
                // The regulator output exists only while the board runs.
                crate::Rail::V33 => live(drivers.powered, board),
                // The supply pins are the board's input. A board that is
                // switched on feeds them; otherwise an external source on the
                // wire decides, and a floating pin drives nothing.
                crate::Rail::V5 | crate::Rail::Vin => live(drivers.power_switch, board),
                crate::Rail::Gnd => true,
            };
            if !live {
                // A dead rail does not float: its load and bleed path hold it
                // near ground, and anything that supplies the board from
                // outside still wins.
                node.down += 1.0 / DEAD_OHMS;
                return;
            }
            Drive::strong(rail.level())
        }
    };
    match (drive.level, drive.strength) {
        (Level::HighZ, _) => {}
        (Level::High, Strength::Weak) => node.up += 1.0 / PULL_OHMS,
        (Level::Low, Strength::Weak) => node.down += 1.0 / PULL_OHMS,
        (level, Strength::Strong) => match node.strong {
            None => node.strong = Some((level, endpoint)),
            Some((held, first)) if held != level && node.short.is_none() => {
                node.short = Some(format!(
                    "{} and {} drive the net to opposite levels",
                    describe(drivers.flat, first),
                    describe(drivers.flat, endpoint)
                ));
            }
            Some(_) => {}
        },
    }
}

/// Settle every conductor that resistors reach and no strong driver holds.
fn solve_resistors(nodes: &[Node], resistors: &[(usize, usize, f64)], levels: &mut [Level]) {
    const UNSEEN: usize = usize::MAX;
    let mut touching: BTreeMap<usize, Vec<(usize, f64)>> = BTreeMap::new();
    for &(a, b, conductance) in resistors {
        for (from, to) in [(a, b), (b, a)] {
            if nodes[from].fixed().is_none() {
                touching.entry(from).or_default().push((to, conductance));
            }
        }
    }
    let mut position = vec![UNSEEN; nodes.len()];
    for &start in touching.keys() {
        if position[start] != UNSEEN {
            continue;
        }
        // One island of undriven conductors, up to the driven ones around it.
        let mut island = vec![start];
        position[start] = 0;
        let mut next = 0;
        while next < island.len() {
            for &(to, _) in &touching[&island[next]] {
                if nodes[to].fixed().is_none() && position[to] == UNSEEN {
                    position[to] = island.len();
                    island.push(to);
                }
            }
            next += 1;
        }

        // Node equations: each row is `matrix * volts = supplied`.
        let size = island.len();
        let mut matrix = vec![vec![0.0; size]; size];
        let mut supplied = vec![0.0; size];
        let mut held = false;
        for (row, &id) in island.iter().enumerate() {
            let node = &nodes[id];
            matrix[row][row] = node.up + node.down;
            supplied[row] = node.up;
            held |= matrix[row][row] > 0.0;
            for &(to, conductance) in &touching[&id] {
                matrix[row][row] += conductance;
                match nodes[to].fixed() {
                    Some(volts) => {
                        supplied[row] += conductance * volts;
                        held = true;
                    }
                    None => matrix[row][position[to]] -= conductance,
                }
            }
        }
        if !held {
            // Resistors between floating wires: nothing sets a voltage.
            continue;
        }
        // The matrix is symmetric and diagonally dominant, so elimination
        // needs no pivoting.
        for pivot in 0..size {
            for row in pivot + 1..size {
                let factor = matrix[row][pivot] / matrix[pivot][pivot];
                if factor == 0.0 {
                    continue;
                }
                let (above, below) = matrix.split_at_mut(row);
                for (cell, &from) in below[0].iter_mut().zip(&above[pivot]).skip(pivot) {
                    *cell -= factor * from;
                }
                supplied[row] -= factor * supplied[pivot];
            }
        }
        for row in (0..size).rev() {
            let known: f64 = (row + 1..size)
                .map(|column| matrix[row][column] * supplied[column])
                .sum();
            supplied[row] = (supplied[row] - known) / matrix[row][row];
        }
        for (&id, &volts) in island.iter().zip(&supplied) {
            levels[id] = level_of(volts, 1.0);
        }
    }
}

fn describe(flat: &FlatBoard, endpoint: Endpoint) -> String {
    match endpoint {
        // Board 0 keeps the wording every existing conflict message used; a
        // second board is named so a short between two boards is readable.
        Endpoint::Chip(gpio) => format!("chip GPIO{gpio}"),
        Endpoint::ChipOn { board, pin } => format!("chip {board} GPIO{pin}"),
        Endpoint::Rail(rail) => format!("{rail:?}"),
        Endpoint::BoardRail { board, rail } => {
            format!("board {board} {}", rail.header_name())
        }
        Endpoint::Part { part, pin } => {
            let p = &flat.parts[part as usize];
            let name = p.pins.get(pin as usize).map(String::as_str).unwrap_or("?");
            format!("{}:{name}", p.id)
        }
    }
}
