//! The physics of 3DAndreas on Rapier, called from the main thread only.

mod abi;
mod bodies;
mod filter;
mod math;
mod queries;
mod shapes;
mod sleep;
mod water;
mod world;

#[cfg(test)]
mod tests;
