import Foundation

/// 스캔된 Point Cloud Data 저장소
final class ScanStorage: ObservableObject {
    static let shared = ScanStorage()

    let infosRoot = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first!.appendingPathComponent("scanInfos", isDirectory: true)
    let filesRoot = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask).first!.appendingPathComponent("scanFiles", isDirectory: true)

    @Published var infos: [ScanInfo] = [] {
        didSet {
            print("Infos count updated: \(infos.count)")
        }
    }
    
    // 프로젝트 관리 변수
    @Published var projects: [String] = [] {
        didSet {
            print("Projects updated: \(projects)")
        }
    }

    
    func createDirectoryIfNeeded() {
        let fileManager = FileManager.default
        
        if !fileManager.fileExists(atPath: infosRoot.path) {
            do {
                try fileManager.createDirectory(at: infosRoot, withIntermediateDirectories: true, attributes: nil)
                print("Created directory at: \(infosRoot.path)")
            } catch {
                print("Failed to create directory at: \(infosRoot.path), error: \(error.localizedDescription)")
            }
        } else {
            print("Directory already exists at: \(infosRoot.path)")
        }

        if !fileManager.fileExists(atPath: filesRoot.path) {
            do {
                try fileManager.createDirectory(at: filesRoot, withIntermediateDirectories: true, attributes: nil)
                print("Created directory at: \(filesRoot.path)")
            } catch {
                print("Failed to create directory at: \(filesRoot.path), error: \(error.localizedDescription)")
            }
        } else {
            print("Directory already exists at: \(filesRoot.path)")
        }
    }

    
    
    private init() {
        self.updateInfos()
        self.loadProjects()
    }

    private func updateInfos() {
        do {
            if FileManager.default.fileExists(atPath: self.infosRoot.path) == false {
                print("Creating directory at \(self.infosRoot.path)")
                self.createDirectory()
            }

            let urls = try FileManager.default.contentsOfDirectory(at: infosRoot, includingPropertiesForKeys: nil)
            print("Found files at \(infosRoot): \(urls)")

            var infos: [ScanInfo] = []

            for url in urls {
                if let info = getInfo(url: url) {
                    print("Loaded info from \(url): \(info)")
                    infos.append(info)
                } else {
                    print("Failed to load info from \(url)")
                }
            }
            self.infos = infos
            print("Infos loaded: \(infos)")
        } catch {
            print("Failed to update infos: \(error.localizedDescription)")
        }
    }


    private func loadProjects() {
        // 기존에 저장된 프로젝트 목록을 불러옴
        if let savedProjectsData = UserDefaults.standard.data(forKey: "projects") {
            if let savedProjects = try? JSONDecoder().decode([String].self, from: savedProjectsData) {
                self.projects = savedProjects
            }
        }
    }

    private func saveProjects() {
        // 현재 프로젝트 목록을 UserDefaults에 저장
        if let encodedProjects = try? JSONEncoder().encode(self.projects) {
            UserDefaults.standard.set(encodedProjects, forKey: "projects")
        }
    }

    func addProject(_ name: String) {
        guard !projects.contains(name) else { return }
        projects.append(name)
        saveProjects()
    }

    func getProjects() -> [String] {
        return projects
    }
    

    func createDirectory() {
        do {
            try FileManager.default.createDirectory(at: infosRoot, withIntermediateDirectories: true)
            try FileManager.default.createDirectory(at: filesRoot, withIntermediateDirectories: true)
        } catch {
            print("Failed to create directory: \(error.localizedDescription)")
        }
    }

    func getFiles(byProject project: String) -> [ScanInfo] {
        let filteredFiles = infos.filter { $0.project == project }
        print("Filtered Files for \(project): \(filteredFiles)")
        return filteredFiles
    }

    func getFiles(byDate date: Date) -> [ScanInfo] {
        let calendar = Calendar.current
        return infos.filter { calendar.isDate($0.date, inSameDayAs: date) }
    }

    func moveFile(fileName: String, toProject newProject: String) {
        guard let index = infos.firstIndex(where: { $0.fileName == fileName }) else { return }
        infos[index].project = newProject
        saveUpdatedInfo(infos[index])
    }

    private func saveUpdatedInfo(_ updatedInfo: ScanInfo) {
        let encoder = JSONEncoder()
        encoder.outputFormatting = .prettyPrinted
        encoder.dateEncodingStrategy = .iso8601

        let infoUrl = infosRoot.appendingPathComponent(updatedInfo.fileName)

        do {
            let infoData = try encoder.encode(updatedInfo)
            // 원자적 쓰기: 먼저 지우고 쓰는 예전 방식은 쓰기 실패 시 정보가 사라졌다.
            try infoData.write(to: infoUrl, options: .atomic)
            updateInfos()
        } catch {
            print("Failed to update info: \(error.localizedDescription)")
        }
    }

    func save(_ ply: ScanData) -> Bool {
        let infoUrl = infosRoot.appendingPathComponent(ply.fileName)
        let fileUrl = filesRoot.appendingPathComponent(ply.fileName)
        print("Saving ScanData to path: \(infoUrl.path)") // 디버그 로그 추가
        print("Project Name: \(ply.project)") // 프로젝트 이름 로그 추가
        let encoder = JSONEncoder()
        encoder.outputFormatting = .prettyPrinted
        encoder.dateEncodingStrategy = .iso8601

        do {
            if FileManager.default.fileExists(atPath: infosRoot.path) == false {
                createDirectory()
            }

            let infoData = try encoder.encode(ply.info)
            // createFile은 실패해도 false만 돌려주고 예외를 던지지 않아, 디스크 오류를
            // 성공으로 보고하게 된다. write(options: .atomic)은 실패 시 throw 한다.
            try infoData.write(to: infoUrl, options: .atomic)
            try ply.lidarData.write(to: fileUrl, options: .atomic)

            // 파일 크기 및 포인트 개수 디버그 로그 추가
            print("Stored LiDAR Data at \(fileUrl.path) with size: \(ply.fileSize) and points: \(ply.points)")

            self.updateInfos()
            return true
        } catch let error {
            print("Failed to store data: \(error.localizedDescription)")
            return false
        }
    }


    func getInfo(url: URL) -> ScanInfo? {
        guard FileManager.default.fileExists(atPath: url.path) else {
            print("File does not exist at path: \(url.path)")
            return nil
        }
        guard let data = FileManager.default.contents(atPath: url.path) else {
            print("Failed to load data at path: \(url.path)")
            return nil
        }

        let decoder = JSONDecoder()
        decoder.dateDecodingStrategy = .iso8601

        do {
            let scanInfo = try decoder.decode(ScanInfo.self, from: data)
            return scanInfo
        } catch let error {
            print("Failed to decode info at path \(url.path): \(error.localizedDescription)")
            return nil
        }
    }

    
    func removeProject(_ name: String) {
        projects.removeAll { $0 == name }
        saveProjects()

        // 해당 프로젝트에 포함된 파일들도 삭제
        let filesToRemove = infos.filter { $0.project == name }
        for file in filesToRemove {
            remove(fileName: file.fileName)
        }
    }

    func remove(fileName: String) {
        let fileManager = FileManager.default
        let urls = [
            infosRoot.appendingPathComponent(fileName),
            filesRoot.appendingPathComponent(fileName)
        ]
        // 한쪽 파일이 이미 없어도 다른 쪽은 지운다. 예전 코드는 첫 removeItem이
        // 던지는 순간 나머지를 건너뛰어 데이터 파일이 고아로 남았다.
        for url in urls where fileManager.fileExists(atPath: url.path) {
            do {
                try fileManager.removeItem(at: url)
            } catch {
                print("Failed to remove file: \(error.localizedDescription)")
            }
        }
        self.updateInfos()
    }

    func fileUrl(fileName: String) -> URL {
        return filesRoot.appendingPathComponent(fileName)
    }

    // 파일 이름 변경 기능 추가
    func renameFile(oldFileName: String, newFileName: String) {
        let trimmedName = newFileName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmedName.isEmpty, trimmedName != oldFileName,
              let index = infos.firstIndex(where: { $0.fileName == oldFileName }) else { return }

        let fileManager = FileManager.default
        let oldInfoUrl = infosRoot.appendingPathComponent(oldFileName)
        let oldFileUrl = filesRoot.appendingPathComponent(oldFileName)
        let newInfoUrl = infosRoot.appendingPathComponent(trimmedName)
        let newFileUrl = filesRoot.appendingPathComponent(trimmedName)

        // 같은 이름이 이미 있으면 덮어쓰지 않는다.
        guard !fileManager.fileExists(atPath: newInfoUrl.path),
              !fileManager.fileExists(atPath: newFileUrl.path) else {
            print("Failed to rename file: \(trimmedName) already exists")
            return
        }

        // 예전 코드는 이름을 바꾼 ScanInfo를 새 경로에 먼저 써 버려서, 이어지는
        // moveItem(옛 정보 파일 -> 새 정보 파일)이 '대상이 이미 있음'으로 실패하고
        // 정보 JSON이 두 개로 늘어났다. 이제 데이터 파일과 정보 파일을 옮긴 뒤
        // 새 위치에 정보를 쓴다. 중간에 실패하면 데이터 파일을 원래 이름으로 되돌린다.
        var movedData = false
        do {
            if fileManager.fileExists(atPath: oldFileUrl.path) {
                try fileManager.moveItem(at: oldFileUrl, to: newFileUrl)
                movedData = true
            }

            var updatedInfo = infos[index]
            updatedInfo.fileName = trimmedName
            let encoder = JSONEncoder()
            encoder.outputFormatting = .prettyPrinted
            encoder.dateEncodingStrategy = .iso8601
            let infoData = try encoder.encode(updatedInfo)
            try infoData.write(to: newInfoUrl, options: .atomic)

            if fileManager.fileExists(atPath: oldInfoUrl.path) {
                try fileManager.removeItem(at: oldInfoUrl)
            }
        } catch {
            if movedData {
                try? fileManager.moveItem(at: newFileUrl, to: oldFileUrl)
                try? fileManager.removeItem(at: newInfoUrl)
            }
            print("Failed to rename file: \(error.localizedDescription)")
        }

        updateInfos()
    }
}
