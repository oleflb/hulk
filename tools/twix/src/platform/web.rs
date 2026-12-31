use std::sync::{Arc, Mutex};

use ros_z::parameter::Parameters;
use ros_z_debug::query::{
    Connection, Cursor, CursorHandle, Live, LiveRetention, RemoteConnector, TopicList,
    TopicSnapshot,
};
use tokio::sync::watch;

use super::RobotBackend;

pub(super) struct Resources {
    namespaces: watch::Sender<Vec<String>>,
    offline_topics: watch::Sender<Arc<TopicSnapshot>>,
    services: Mutex<Option<(RemoteConnector, Parameters)>>,
}

// A stationary cursor keeps pending observations asleep until the launcher retargets them.
fn offline_connection(topics: &watch::Sender<Arc<TopicSnapshot>>) -> Connection {
    let live = Live::from_source(
        "/".into(),
        TopicList::new(topics.subscribe()),
        LiveRetention::default(),
        Default::default,
        |_| {},
    );
    Connection {
        backend: Arc::new(live),
        cursor: CursorHandle::new(Cursor::At(Default::default())),
    }
}

impl RobotBackend {
    pub(crate) fn spawn(&self, task: impl Future<Output = ()> + 'static) {
        wasm_bindgen_futures::spawn_local(task);
    }

    pub fn offline() -> Arc<Self> {
        let (offline_topics, _) = watch::channel(Arc::new(TopicSnapshot {
            loading: true,
            ..Default::default()
        }));
        let connection = offline_connection(&offline_topics);
        let resources = Resources {
            namespaces: watch::channel(Vec::new()).0,
            offline_topics,
            services: Mutex::default(),
        };
        Arc::new(
            Self::from_connection(resources, connection, "/".into())
                .expect("root namespace is valid"),
        )
    }

    pub fn connect_live(
        &self,
        connection: Connection,
        remote: RemoteConnector,
        parameters: Parameters,
    ) {
        *self.resources.services.lock().expect("session services") = Some((remote, parameters));
        *self.live.lock().expect("live connection mutex") =
            (connection.backend.clone(), Cursor::Live);
        self.set_connection(connection);
    }

    pub(crate) fn remote_connector(&self) -> Option<RemoteConnector> {
        self.resources
            .services
            .lock()
            .expect("session services")
            .as_ref()
            .map(|(remote, _)| remote.clone())
    }

    pub(crate) fn parameters(&self) -> Option<Parameters> {
        self.resources
            .services
            .lock()
            .expect("session services")
            .as_ref()
            .map(|(_, parameters)| parameters.clone())
    }

    pub fn disconnect(&self) {
        self.replay().reset();
        self.resources
            .services
            .lock()
            .expect("session services")
            .take();
        self.set_namespaces(Vec::new());
        let offline = offline_connection(&self.resources.offline_topics);
        *self.live.lock().expect("live connection mutex") =
            (offline.backend.clone(), offline.cursor.position().cursor);
        self.set_connection(offline);
    }

    pub fn namespaces(&self) -> Vec<String> {
        self.resources.namespaces.borrow().clone()
    }

    pub(crate) fn watch_namespaces(&self) -> watch::Receiver<Vec<String>> {
        self.resources.namespaces.subscribe()
    }

    pub fn set_namespaces(&self, namespaces: Vec<String>) {
        self.resources.namespaces.send_replace(namespaces);
    }
}

#[test]
fn disconnect_clears_discovery_but_preserves_the_target() {
    let backend = RobotBackend::offline();
    backend.set_namespace("/robot".into()).unwrap();
    backend.set_namespaces(vec!["/robot".into()]);
    let before = backend.presentation_identity();
    backend.disconnect();
    assert!(backend.namespaces().is_empty());
    assert_eq!(backend.namespace(), "/robot");
    assert_ne!(before, backend.presentation_identity());
}
