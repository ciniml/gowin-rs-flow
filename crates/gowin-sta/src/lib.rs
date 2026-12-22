//! 静的タイミング解析。
//!
//! - `delay`: Apicula の DB から作る遅延モデル（規則は nextpnr と同じ）
//! - `route_delay`: 配線の木の遅延
//! - `graph`: タイミンググラフと解析（セットアップ、ホールド、重要度）
//! - `pnr`: 配置配線済みネットリスト（nextpnr の JSON）の解析
//! - `sdc`: クロックの制約
//!
//! IO バッファ（IBUF/OBUF）の遅延は DB にないので、入力から FF、FF から出力の経路は解析しない。

pub mod delay;
pub mod graph;
pub mod pnr;
pub mod route_delay;
pub mod sdc;
