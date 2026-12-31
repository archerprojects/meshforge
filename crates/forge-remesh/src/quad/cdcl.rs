//! # Local CDCL SAT
//!
//! MeshForge — quad remesh local SAT | v1.0.0 | Thursday 31 December 2026
//!
//! A small, deterministic conflict-driven clause-learning (CDCL) SAT solver,
//! for the flip-fix problems [`super::flow::solve_local`] builds. QuadriFlow's
//! `localsat.cpp` (`SolveSatProblem`) writes the same CNF to a file and runs
//! the `minisat` binary on it; MeshForge ships no `minisat`, so the CNF is
//! solved here instead. The search is minisat's own shape: two-watched-literal
//! unit propagation, 1-UIP conflict analysis with clause learning, and
//! non-chronological backjumping, with activity-ordered branching (the lowest
//! variable index breaks ties) and each variable's preferred phase tried first
//! (the reference steers `minisat` to the current value the same way, through
//! the sign of its literal). There is no wall clock and no randomness, so the
//! result repeats for a given problem; a budget on decisions stands in for the
//! reference's `minisat` timeout. Restarts are left out: the flip problems are
//! tiny, and clause learning alone makes the search terminating.
//!
//! Clauses are DIMACS integers: a variable is `1..=num_vars`, negated by a
//! minus sign. On [`Outcome::Sat`] the model is indexed by variable (0-based).
//!
//! Built 0.0.87.

/// How a CNF ended.
#[derive(Debug, Clone, PartialEq, Eq)]
pub(crate) enum Outcome {
    /// Satisfiable; one model, `model[v]` the truth of variable `v` (0-based).
    Sat(Vec<bool>),
    /// No model exists.
    Unsat,
    /// The decision budget ran out before the search finished.
    Budget,
}

/// A literal: `variable << 1 | sign`, the sign bit 1 meaning negated.
type Lit = usize;

#[inline]
fn not(l: Lit) -> Lit {
    l ^ 1
}
#[inline]
fn lit_var(l: Lit) -> usize {
    l >> 1
}
#[inline]
fn lit_neg(l: Lit) -> bool {
    l & 1 == 1
}
#[inline]
fn lit_from_dimacs(d: i32) -> Lit {
    let v = (d.unsigned_abs() - 1) as usize;
    (v << 1) | usize::from(d < 0)
}

struct Clause {
    /// The first two are the watched literals.
    lits: Vec<Lit>,
}

struct Solver {
    nv: usize,
    clauses: Vec<Clause>,
    /// Per literal: the clauses watching its negation (woken when the literal
    /// becomes true).
    watches: Vec<Vec<usize>>,
    /// Per variable: its truth, `None` while unassigned.
    asgn: Vec<Option<bool>>,
    /// Per variable: the decision level it was set at, `-1` while unassigned.
    level: Vec<i32>,
    /// Per variable: the clause that forced it (`-1` for a decision or none).
    reason: Vec<i32>,
    trail: Vec<Lit>,
    trail_lim: Vec<usize>,
    qhead: usize,
    activity: Vec<f64>,
    var_inc: f64,
    /// Per variable: the phase tried first.
    phase: Vec<bool>,
    seen: Vec<bool>,
    decisions: usize,
}

impl Solver {
    fn new(nv: usize, phase: &[bool]) -> Self {
        Solver {
            nv,
            clauses: Vec::new(),
            watches: vec![Vec::new(); 2 * nv.max(1)],
            asgn: vec![None; nv],
            level: vec![-1; nv],
            reason: vec![-1; nv],
            trail: Vec::new(),
            trail_lim: Vec::new(),
            qhead: 0,
            activity: vec![0.0; nv],
            var_inc: 1.0,
            phase: (0..nv)
                .map(|v| phase.get(v).copied().unwrap_or(false))
                .collect(),
            seen: vec![false; nv],
            decisions: 0,
        }
    }

    #[inline]
    fn value_lit(&self, l: Lit) -> Option<bool> {
        self.asgn[lit_var(l)].map(|b| b != lit_neg(l))
    }

    #[inline]
    fn decision_level(&self) -> i32 {
        self.trail_lim.len() as i32
    }

    #[inline]
    fn new_decision_level(&mut self) {
        self.trail_lim.push(self.trail.len());
    }

    /// Set `l` true. `false` if it is already false (a conflict at the root).
    fn enqueue(&mut self, l: Lit, reason: i32) -> bool {
        match self.value_lit(l) {
            Some(true) => true,
            Some(false) => false,
            None => {
                let v = lit_var(l);
                self.asgn[v] = Some(!lit_neg(l));
                self.level[v] = self.decision_level();
                self.reason[v] = reason;
                self.trail.push(l);
                true
            }
        }
    }

    /// Add a DIMACS clause at the root. `false` when it makes the formula
    /// unsatisfiable at once (an empty clause, or a unit that conflicts).
    fn add_clause(&mut self, dim: &[i32]) -> bool {
        let mut lits: Vec<Lit> = Vec::new();
        for &d in dim {
            let l = lit_from_dimacs(d);
            if lits.iter().any(|&x| x == not(l)) {
                // A tautology: always satisfied.
                return true;
            }
            if !lits.contains(&l) {
                lits.push(l);
            }
        }
        if lits.is_empty() {
            return false;
        }
        if lits.len() == 1 {
            return self.enqueue(lits[0], -1);
        }
        let cref = self.clauses.len();
        self.watches[not(lits[0])].push(cref);
        self.watches[not(lits[1])].push(cref);
        self.clauses.push(Clause { lits });
        true
    }

    fn bump(&mut self, v: usize) {
        self.activity[v] += self.var_inc;
        if self.activity[v] > 1e100 {
            for a in &mut self.activity {
                *a *= 1e-100;
            }
            self.var_inc *= 1e-100;
        }
    }

    fn decay(&mut self) {
        self.var_inc /= 0.95;
    }

    /// Unit propagation. Returns the clause that became empty, if any.
    fn propagate(&mut self) -> Option<usize> {
        while self.qhead < self.trail.len() {
            let p = self.trail[self.qhead];
            self.qhead += 1;
            let mut ws = std::mem::take(&mut self.watches[p]);
            let mut conflict: Option<usize> = None;
            let mut i = 0;
            while i < ws.len() {
                let cref = ws[i];
                // Keep the newly false watched literal at index 1.
                if self.clauses[cref].lits[0] == not(p) {
                    self.clauses[cref].lits.swap(0, 1);
                }
                let first = self.clauses[cref].lits[0];
                if self.value_lit(first) == Some(true) {
                    // Already satisfied: keep the watch.
                    i += 1;
                    continue;
                }
                // Look for a new, non-false literal to watch.
                let len = self.clauses[cref].lits.len();
                let mut moved = false;
                for k in 2..len {
                    let lk = self.clauses[cref].lits[k];
                    if self.value_lit(lk) != Some(false) {
                        self.clauses[cref].lits[1] = lk;
                        self.clauses[cref].lits[k] = not(p);
                        self.watches[not(lk)].push(cref);
                        ws.swap_remove(i);
                        moved = true;
                        break;
                    }
                }
                if moved {
                    continue;
                }
                // No new watch: `first` is the only hope.
                match self.value_lit(first) {
                    Some(false) => {
                        conflict = Some(cref);
                        break;
                    }
                    _ => {
                        i += 1;
                        if !self.enqueue(first, cref as i32) {
                            conflict = Some(cref);
                            break;
                        }
                    }
                }
            }
            self.watches[p] = ws;
            if conflict.is_some() {
                return conflict;
            }
        }
        None
    }

    /// 1-UIP analysis: the learnt clause (its asserting literal first, the
    /// next-highest level second) and the level to back-jump to.
    fn analyze(&mut self, confl0: usize) -> (Vec<Lit>, i32) {
        let mut learnt: Vec<Lit> = vec![0]; // slot 0 holds the UIP
        let mut counter = 0i32;
        let mut p: Lit = usize::MAX;
        let mut confl = confl0;
        let mut index = self.trail.len();
        loop {
            let lits = self.clauses[confl].lits.clone();
            // For a reason clause, lits[0] is the implied literal `p`: skip it.
            let start = if p == usize::MAX { 0 } else { 1 };
            for &q in lits.iter().skip(start) {
                let v = lit_var(q);
                if !self.seen[v] && self.level[v] > 0 {
                    self.seen[v] = true;
                    self.bump(v);
                    if self.level[v] >= self.decision_level() {
                        counter += 1;
                    } else {
                        learnt.push(q);
                    }
                }
            }
            loop {
                index -= 1;
                if self.seen[lit_var(self.trail[index])] {
                    break;
                }
            }
            p = self.trail[index];
            self.seen[lit_var(p)] = false;
            counter -= 1;
            if counter <= 0 {
                break;
            }
            confl = self.reason[lit_var(p)] as usize;
        }
        learnt[0] = not(p);
        let mut btlevel = 0i32;
        if learnt.len() > 1 {
            let mut maxi = 1;
            for j in 2..learnt.len() {
                if self.level[lit_var(learnt[j])] > self.level[lit_var(learnt[maxi])] {
                    maxi = j;
                }
            }
            learnt.swap(1, maxi);
            btlevel = self.level[lit_var(learnt[1])];
        }
        for &q in &learnt {
            self.seen[lit_var(q)] = false;
        }
        (learnt, btlevel)
    }

    fn cancel_until(&mut self, level: i32) {
        if self.decision_level() <= level {
            return;
        }
        let lim = self.trail_lim[level as usize];
        for k in (lim..self.trail.len()).rev() {
            let l = self.trail[k];
            let v = lit_var(l);
            self.phase[v] = !lit_neg(l);
            self.asgn[v] = None;
            self.level[v] = -1;
            self.reason[v] = -1;
        }
        self.trail.truncate(lim);
        self.trail_lim.truncate(level as usize);
        self.qhead = lim;
    }

    /// The unassigned variable of highest activity (lowest index on a tie),
    /// as a literal in its preferred phase.
    fn pick_branch(&self) -> Option<Lit> {
        let mut best: Option<usize> = None;
        let mut best_act = f64::NEG_INFINITY;
        for v in 0..self.nv {
            if self.asgn[v].is_none() && self.activity[v] > best_act {
                best_act = self.activity[v];
                best = Some(v);
            }
        }
        best.map(|v| (v << 1) | usize::from(!self.phase[v]))
    }

    fn run(&mut self, budget: usize) -> Outcome {
        loop {
            if let Some(confl) = self.propagate() {
                if self.decision_level() == 0 {
                    return Outcome::Unsat;
                }
                let (learnt, bt) = self.analyze(confl);
                self.cancel_until(bt);
                if learnt.len() == 1 {
                    self.enqueue(learnt[0], -1);
                } else {
                    let cref = self.clauses.len();
                    self.watches[not(learnt[0])].push(cref);
                    self.watches[not(learnt[1])].push(cref);
                    let asserting = learnt[0];
                    self.clauses.push(Clause { lits: learnt });
                    self.enqueue(asserting, cref as i32);
                }
                self.decay();
            } else {
                match self.pick_branch() {
                    None => {
                        let model = (0..self.nv)
                            .map(|v| self.asgn[v].unwrap_or(false))
                            .collect();
                        return Outcome::Sat(model);
                    }
                    Some(l) => {
                        self.decisions += 1;
                        if self.decisions > budget {
                            return Outcome::Budget;
                        }
                        self.new_decision_level();
                        self.enqueue(l, -1);
                    }
                }
            }
        }
    }
}

/// Solve a CNF over `num_vars` variables. `clauses` are DIMACS lists; `phase`
/// gives each variable's first-tried truth (shorter or empty defaults to
/// `false`); `decision_budget` caps the decisions before [`Outcome::Budget`].
pub(crate) fn solve(
    num_vars: usize,
    clauses: &[Vec<i32>],
    phase: &[bool],
    decision_budget: usize,
) -> Outcome {
    let mut s = Solver::new(num_vars, phase);
    for c in clauses {
        if !s.add_clause(c) {
            return Outcome::Unsat;
        }
    }
    s.run(decision_budget)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn holds(clauses: &[Vec<i32>], model: &[bool]) -> bool {
        clauses.iter().all(|c| {
            c.iter().any(|&d| {
                let v = (d.unsigned_abs() - 1) as usize;
                model[v] == (d > 0)
            })
        })
    }

    #[test]
    fn unit_and_implication() {
        // (x1) ∧ (¬x1 ∨ x2) ⇒ x1, x2 true.
        let clauses = vec![vec![1], vec![-1, 2]];
        match solve(2, &clauses, &[], 100) {
            Outcome::Sat(m) => {
                assert_eq!(m, vec![true, true]);
                assert!(holds(&clauses, &m));
            }
            other => panic!("expected Sat, got {other:?}"),
        }
    }

    #[test]
    fn a_plain_contradiction_is_unsat() {
        assert_eq!(solve(1, &[vec![1], vec![-1]], &[], 100), Outcome::Unsat);
    }

    #[test]
    fn phase_steers_the_first_model() {
        // Only (x1 ∨ x2); phase prefers both false, so the search must flip
        // one. The lowest index is decided first, kept false, forcing x2.
        let clauses = vec![vec![1, 2]];
        match solve(2, &clauses, &[false, false], 100) {
            Outcome::Sat(m) => {
                assert_eq!(m, vec![false, true]);
            }
            other => panic!("expected Sat, got {other:?}"),
        }
    }

    #[test]
    fn pigeonhole_3_into_2_is_unsat() {
        // x(p,h) = (p-1)*2 + h, p in 1..=3, h in 1..=2.
        let v = |p: i32, h: i32| (p - 1) * 2 + h;
        let mut clauses: Vec<Vec<i32>> = Vec::new();
        for p in 1..=3 {
            clauses.push(vec![v(p, 1), v(p, 2)]);
        }
        for h in 1..=2 {
            for p in 1..=3 {
                for q in (p + 1)..=3 {
                    clauses.push(vec![-v(p, h), -v(q, h)]);
                }
            }
        }
        assert_eq!(solve(6, &clauses, &[], 10_000), Outcome::Unsat);
    }

    #[test]
    fn the_same_problem_gives_the_same_model() {
        let clauses = vec![vec![1, 2, 3], vec![-1, 2], vec![-2, 3], vec![-3, 1]];
        let a = solve(3, &clauses, &[false, true, false], 1000);
        let b = solve(3, &clauses, &[false, true, false], 1000);
        assert_eq!(a, b);
        match a {
            Outcome::Sat(m) => assert!(holds(&clauses, &m)),
            other => panic!("expected Sat, got {other:?}"),
        }
    }

    #[test]
    fn the_budget_stops_the_search() {
        // Needs a decision (both literals open), so zero decisions gives up.
        assert_eq!(solve(2, &[vec![1, 2]], &[false, false], 0), Outcome::Budget);
    }
}
