//! What the spindle lift does, without any hardware. Tested with `cargo test-logic`.
#![cfg_attr(not(test), no_std)]

pub mod config;
pub mod input;
pub mod memory;
pub mod motion;
pub mod report;
pub mod screen;
pub mod tmc;
pub mod ui;

#[cfg(test)]
mod simulation;
