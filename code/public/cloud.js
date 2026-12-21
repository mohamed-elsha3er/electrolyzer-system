import { initializeApp } from "https://www.gstatic.com/firebasejs/11.10.0/firebase-app.js";
import {
  getAuth, setPersistence, browserSessionPersistence, onAuthStateChanged,
  signInWithEmailAndPassword, signOut
} from "https://www.gstatic.com/firebasejs/11.10.0/firebase-auth.js";
import {
  getDatabase, ref, onValue, get, remove
} from "https://www.gstatic.com/firebasejs/11.10.0/firebase-database.js";
import { firebaseConfig } from "./firebase-config.js";

const app = initializeApp(firebaseConfig);
const auth = getAuth(app);
const db = getDatabase(app);
const statusPath = ref(db, "electrolyzer/status");
const requestPath = ref(db, "electrolyzer/request");
const ackPath = ref(db, "electrolyzer/ack");
const historyPath = ref(db, "electrolyzer/history");
const operations = {
  "/api/cell?on=1": "start",
  "/api/cell?on=0": "stop",
  "/api/toggle?dev=p1": "refill",
  "/api/toggle?dev=autorefill": "autoRefill",
  "/api/cal_mq8": "calibrate",
  "/api/reset": "reset",
  "/api/pump?id=1&mode=auto": "p1Auto",
  "/api/pump?id=1&mode=manual": "p1Manual",
  "/api/pump?id=1&on=1": "p1Start",
  "/api/pump?id=1&on=0": "p1Stop",
  "/api/pump?id=2&mode=auto": "p2Auto",
  "/api/pump?id=2&mode=manual": "p2Manual",
  "/api/pump?id=2&on=1": "p2Start",
  "/api/pump?id=2&on=0": "p2Stop",
  "/api/valve?mode=auto": "valveAuto",
  "/api/valve?mode=manual": "valveManual",
  "/api/valve?on=1": "valveOpen",
  "/api/valve?on=0": "valveClose"
};

const form = document.getElementById("sign-in");
const signOutButton = document.getElementById("sign-out");
const feedback = document.getElementById("cloud-feedback");
let gatewayConnected = false;
let serverOffset = null;
let status = null;
let ack = null;
let listeners = [];
const authCallbacks = [];

export function onAuthChange(cb) {
  authCallbacks.push(cb);
  cb(Boolean(auth.currentUser));
}

onValue(ref(db, ".info/connected"), snap => { gatewayConnected = snap.val() === true; });
onValue(ref(db, ".info/serverTimeOffset"), snap => { serverOffset = snap.val(); });

onAuthStateChanged(auth, user => {
  listeners.forEach(unsubscribe => unsubscribe());
  listeners = [];
  status = ack = null;
  form.hidden = Boolean(user);
  signOutButton.hidden = !user;
  feedback.textContent = "";
  authCallbacks.forEach(cb => cb(Boolean(user)));
  if (!user) return;
  const denied = () => { feedback.textContent = "الحساب غير مصرح له بالوصول"; };
  listeners.push(onValue(statusPath, snap => { status = snap.val(); }, denied));
  listeners.push(onValue(ackPath, snap => { ack = snap.val(); }, denied));
});

form.addEventListener("submit", async event => {
  event.preventDefault();
  const fields = new FormData(form);
  try {
    await setPersistence(auth, browserSessionPersistence);
    await signInWithEmailAndPassword(auth, fields.get("email"), fields.get("password"));
    form.reset();
  } catch {
    feedback.textContent = "تعذّر تسجيل الدخول";
  }
});
signOutButton.addEventListener("click", () => signOut(auth));

function deviceOnline() {
  if (!auth.currentUser || !gatewayConnected || serverOffset === null || !status?.session) return false;
  const age = Date.now() + serverOffset - status.updatedAt;
  return age >= -2000 && age <= 15000;
}

const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

export async function dashboardRequest(url) {
  if (!deviceOnline()) throw new Error("وحدة التحكم غير متصلة أو القراءات قديمة");
  if (url === "/api/status") return Response.json(status);

  const op = operations[url];
  if (!op) throw new Error("أمر غير معروف");
  if (op === "start" && !confirm("تشغيل الخلية عن بُعد؟ تأكد أن الموقع جاهز للتشغيل.")) {
    throw new Error("تم إلغاء الطلب");
  }

  const id = crypto.randomUUID();
  const session = status.session;
  const uid = auth.currentUser.uid;
  try {
    const token = await auth.currentUser.getIdToken();
    if (!deviceOnline() || auth.currentUser?.uid !== uid || status.session !== session) {
      throw new Error("device disconnected");
    }
    const endpoint = new URL(requestPath.toString() + ".json");
    endpoint.searchParams.set("auth", token);
    const request = {id, session, op, issuedAt: Math.round(Date.now() + serverOffset)};
    const response = await fetch(endpoint, {
      method: "PUT",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify(request),
      signal: AbortSignal.timeout(4000)
    });
    if (response.status === 401 || response.status === 403) {
      throw new Error("denied");
    }
    if (!response.ok) throw new Error("request failed");
  } catch (error) {
    if (error.message === "denied") {
      throw new Error("رفض الخادم الطلب أو توجد عملية قيد التنفيذ");
    }
    throw new Error("تعذّر تأكيد إرسال الأمر. تحقق من الحالة قبل إعادة المحاولة");
  }

  const deadline = Date.now() + 18000;
  while (Date.now() < deadline && auth.currentUser?.uid === uid && status?.session === session) {
    if (ack?.id === id && ack.session === session) {
      if (!ack.accepted) throw new Error("رفضت وحدة التحكم الأمر. تحقق من الحالة والإنذارات");
      return new Response(op === "calibrate" ? "CALIBRATED" : "OK");
    }
    await wait(200);
  }
  throw new Error("لم يصل تأكيد من وحدة التحكم. تحقق من حالة الخلية قبل إعادة المحاولة");
}

export async function fetchHistoryRecords() {
  if (!auth.currentUser) throw new Error("يرجى تسجيل الدخول أولاً");
  const snap = await get(historyPath);
  if (!snap.exists()) return [];
  const raw = snap.val();
  return Object.values(raw).sort((a, b) => (a.ts || 0) - (b.ts || 0));
}

export async function clearHistoryRecords() {
  if (!auth.currentUser) throw new Error("يرجى تسجيل الدخول أولاً");
  await remove(historyPath);
}
