use std::collections::BTreeSet;
use std::sync::{
    Arc, Mutex, MutexGuard,
    atomic::{AtomicU64, Ordering},
};

use crate::replay::ReplaySession;
use color_eyre::{Result, eyre::Context as _};
use ros_z_debug::{
    TopicObserver, TopicObserverOptions,
    query::{Backend, Connection, Cursor, CursorHandle, RemoteMcap, TopicList},
};

#[cfg_attr(target_arch = "wasm32", path = "platform/web.rs")]
#[cfg_attr(not(target_arch = "wasm32"), path = "platform/native.rs")]
mod platform;

pub struct RobotBackend {
    resources: platform::Resources,
    observer: TopicObserver,
    namespace: Mutex<String>,
    connection_generation: AtomicU64,
    connection: Mutex<Connection>,
    live: Mutex<(Arc<dyn Backend>, Cursor)>,
    replay: Mutex<ReplaySession>,
}

impl RobotBackend {
    pub fn discovered_namespaces<'a>(
        nodes: impl Iterator<Item = &'a ros_z::entity::NodeEntity>,
    ) -> Vec<String> {
        nodes
            .map(|node| node.namespace.trim_matches('/'))
            .filter(|namespace| *namespace != "_twix")
            .collect::<BTreeSet<_>>()
            .into_iter()
            .map(|namespace| format!("/{namespace}"))
            .collect()
    }

    fn from_connection(
        resources: platform::Resources,
        connection: Connection,
        namespace: String,
    ) -> Result<Self> {
        let options = TopicObserverOptions::with_namespace(namespace.clone())
            .wrap_err("failed to configure initial Twix namespace")?;
        let observer = TopicObserver::from_connection(connection.clone(), options);

        Ok(Self {
            resources,
            observer,
            namespace: Mutex::new(namespace),
            connection_generation: AtomicU64::new(0),
            live: Mutex::new((
                connection.backend.clone(),
                connection.cursor.position().cursor,
            )),
            replay: Mutex::default(),
            connection: Mutex::new(connection),
        })
    }

    pub fn observer(&self) -> &TopicObserver {
        &self.observer
    }

    pub fn observe_dynamic(
        &self,
        topic: &str,
    ) -> ros_z_debug::Result<ros_z_debug::DynamicTopicObservation> {
        let _runtime = self.enter_runtime();
        Ok(self.observer.observe_dynamic(topic)?.spawn())
    }

    pub fn query_connection(&self) -> Connection {
        self.connection.lock().expect("connection mutex").clone()
    }

    pub(crate) fn enter_runtime(&self) -> Option<tokio::runtime::EnterGuard<'_>> {
        #[cfg(not(target_arch = "wasm32"))]
        {
            Some(self.runtime_handle().enter())
        }
        #[cfg(target_arch = "wasm32")]
        {
            None
        }
    }

    pub fn replay(&self) -> MutexGuard<'_, ReplaySession> {
        self.replay.lock().expect("replay mutex")
    }

    pub fn use_recording(&self, remote: Arc<RemoteMcap>, cursor: CursorHandle) {
        self.set_connection(Connection {
            backend: remote,
            cursor,
        });
    }

    pub fn use_live(&self) {
        let (backend, cursor) = self.live.lock().expect("live connection mutex").clone();
        self.set_connection(Connection {
            backend,
            cursor: CursorHandle::new(cursor),
        });
    }

    pub fn topics(&self) -> TopicList {
        self.connection
            .lock()
            .expect("connection mutex")
            .backend
            .topics()
    }

    fn set_connection(&self, connection: Connection) {
        let mut current = self.connection.lock().expect("connection mutex");
        self.observer.set_backend(connection.clone());
        *current = connection;
        self.connection_generation.fetch_add(1, Ordering::Relaxed);
    }

    pub fn namespace(&self) -> String {
        self.namespace
            .lock()
            .expect("namespace mutex should not be poisoned")
            .clone()
    }

    pub fn set_namespace(&self, namespace: String) -> Result<()> {
        let mut current = self
            .namespace
            .lock()
            .expect("namespace mutex should not be poisoned");
        self.observer
            .set_namespace(namespace.clone())
            .wrap_err("failed to set Twix target namespace")?;
        *current = namespace;
        Ok(())
    }

    /// Connection replacements and cursor seeks independently invalidate presentation state.
    pub fn presentation_identity(&self) -> (u64, u64) {
        let connection = self.connection.lock().expect("connection mutex");
        (
            self.connection_generation.load(Ordering::Relaxed),
            connection.cursor.position().revision,
        )
    }
}

#[cfg(all(test, not(target_arch = "wasm32")))]
mod tests {
    use super::*;
    use ros_z_debug::query::{Cursor, CursorHandle, Live, LiveRetention};
    use tokio::runtime::Handle;

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn backend_keeps_its_namespace_separate_from_target_and_environment() {
        const CHILD: &str = "TWIX_NAMESPACE_TEST_CHILD";
        if std::env::var_os(CHILD).is_some() {
            let backend = RobotBackend::isolated_for_test(Handle::current(), "/target".into())
                .await
                .unwrap();
            assert_eq!(backend.node().namespace(), "/_twix");
            assert_eq!(backend.namespace(), "/target");
            return;
        }

        let output = std::process::Command::new(std::env::current_exe().unwrap())
            .args([
                "--exact",
                "backend::tests::backend_keeps_its_namespace_separate_from_target_and_environment",
            ])
            .env(CHILD, "1")
            .env("ROS_Z_NAMESPACE", "/invalid/*")
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}\n{}",
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 1)]
    async fn connection_replacements_have_distinct_presentation_identities_at_revision_zero() {
        let backend = RobotBackend::isolated_for_test(Handle::current(), "/".into())
            .await
            .unwrap();
        let initial = backend.presentation_identity();
        assert_eq!(initial.1, 0);

        backend.set_connection(Connection {
            backend: Arc::new(Live::new(backend.node(), LiveRetention::default())),
            cursor: CursorHandle::new(Cursor::Live),
        });
        let replacement = backend.presentation_identity();
        assert_eq!(replacement.1, 0);
        assert_ne!(replacement.0, initial.0);

        backend.use_live();
        let live = backend.presentation_identity();
        assert_eq!(live.1, 0);
        assert_ne!(live.0, replacement.0);
        assert_ne!(live.0, initial.0);
    }
}
